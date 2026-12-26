"""What Unreal's header tool writes for a header, as far as running RAMMS's components outside Unreal needs it: a
.generated.h beside each header with reflected types, whose GENERATED_BODY() gives a class its Super, ThisClass and
StaticClass(), and every reflected type a VisitProperties() that names its properties (shim/ShimImport.h fills them from text).

    python reflect.py OUT_DIR HEADER_OR_FOLDER ...
"""
import os
import re
import sys


def strip(text):
    """The text with comments and strings blanked, every line where it was."""
    out, i, n = [], 0, len(text)
    while i < n:
        two = text[i:i + 2]
        if two == "//":
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif two == "/*":
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r"[^\n]", " ", text[i:j]))
            i = j
        elif text[i] == '"' or (text[i] == "'" and not (i and (text[i - 1].isalnum() or text[i - 1] == "_"))):   # (not the ' of 1'000)
            j = i + 1
            while j < n and text[j] != text[i]:
                j += 2 if text[j] == "\\" else 1
            out.append(text[i] + " " * (j - i - 1) + text[i])
            i = j + 1
        else:
            out.append(text[i])
            i += 1
    return "".join(out)


def match(text, i, a, b):
    """The index past the bracket that closes the one at i."""
    depth = 0
    for k in range(i, len(text)):
        depth += (text[k] == a) - (text[k] == b)
        if depth == 0:
            return k + 1
    raise ValueError("unbalanced %s" % a)


HEAD = re.compile(r"\b(UCLASS|USTRUCT|UINTERFACE)\s*\(")
DECL = re.compile(r"\s*(?:template\s*<[^>]*>\s*)?(class|struct)\s+(?:\w+_API\s+)?(\w+)\s*(?:final\s*)?(?::\s*([^{]+))?\{")


def types(text):
    """(kind, name, parent, line of its GENERATED_BODY, [property names]) of every reflected type in a header."""
    s = strip(text)
    found = []
    for m in HEAD.finditer(s):
        d = DECL.match(s, match(s, m.end() - 1, "(", ")"))
        if not d:
            continue
        found.append((m.group(1), d.group(2), (d.group(3) or "").strip(), d.end() - 1))
    # An interface's I class carries a GENERATED_BODY of its own, without a macro before it.
    for m in re.finditer(r"\bclass\s+(?:\w+_API\s+)?(I\w+)\s*(?::\s*([^{]+))?\{", s):
        body = s[m.end():match(s, m.end() - 1, "{", "}")]
        if "GENERATED_BODY" in body:
            found.append(("IINTERFACE", m.group(1), (m.group(2) or "").strip(), m.end() - 1))
    out = []
    for kind, name, bases, at in found:
        end = match(s, at, "{", "}")
        body = s[at:end]
        g = body.find("GENERATED_BODY")
        if g < 0:
            g = body.find("GENERATED_USTRUCT_BODY")
        if g < 0:
            continue
        line = s.count("\n", 0, at + g) + 1
        parents = [re.sub(r"\b(public|protected|private|virtual)\b", "", b).strip() for b in re.split(r",(?![^<]*>)", bases) if b.strip()]
        props = []
        for p in re.finditer(r"\bUPROPERTY\s*\(", body):
            q = match(body, p.end() - 1, "(", ")")
            decl = body[q:body.index(";", q)]
            decl = re.sub(r"\bUE_DEPRECATED\w*\([^)]*\)", "", decl)
            decl = decl.split("=", 1)[0]
            brace = decl.find("{")
            decl = (decl if brace < 0 else decl[:brace]).strip()
            decl = re.sub(r":\s*\d+$", "", decl).strip()  # a bit field
            w = re.search(r"(\w+)\s*(\[[^\]]*\])?$", decl)
            if w:
                props.append((w.group(1), bool(re.search(r":\s*\d+\s*$", body[q:body.index(";", q)].split("=")[0]))))
        out.append((kind, name, parents, line, props, events(body)))
    return out


def split(args):
    """The arguments of a declaration, one by one (a comma inside <> or () is not between two)."""
    out, depth, at = [], 0, ""
    for c in args:
        depth += (c in "<(") - (c in ">)")
        if c == "," and depth == 0:
            out.append(at)
            at = ""
        else:
            at += c
    return [a.strip() for a in out + [at] if a.strip()]


def events(body):
    """(name, what it returns, arguments, const, whether it has a body in C++) of a type's Blueprint events."""
    out = []
    for m in re.finditer(r"\bUFUNCTION\s*\(", body):
        q = match(body, m.end() - 1, "(", ")")
        spec = body[m.end():q]
        if "BlueprintNativeEvent" not in spec and "BlueprintImplementableEvent" not in spec:
            continue
        d = re.compile(r"\s*(?:virtual\s+)?([\w:<>*&,\s]+?)\s*\b(\w+)\s*\(").match(body, q)
        end = match(body, d.end() - 1, "(", ")")
        out.append((d.group(2), d.group(1), body[d.end():end - 1], body[end:body.index(";", end)].strip() == "const", "NativeEvent" in spec))
    return out


ENUM = re.compile(r"\bUENUM\s*\(")


def enums(text):
    """(name, underlying type, [(enumerator, value)]) of every reflected enum class in a header."""
    s, out = strip(text), []
    for m in ENUM.finditer(s):
        d = re.compile(r"\s*enum\s+class\s+(?:\w+_API\s+)?(\w+)\s*(?::\s*(\w+))?\s*\{").match(s, match(s, m.end() - 1, "(", ")"))
        if not d:
            continue
        body = s[d.end():match(s, d.end() - 1, "{", "}") - 1]
        body = re.sub(r"UMETA\s*\([^)]*\)", "", body)
        value, items = -1, []
        for part in body.split(","):
            part = part.strip()
            if not part:
                continue
            name, _, given = part.partition("=")
            name, given = name.strip(), given.strip()
            if given:
                try:
                    value = int(eval(given, {}, dict(items)))
                except Exception:
                    items = None
                    break
            else:
                value += 1
            items.append((name, value))
        if items is not None:
            out.append((d.group(1), d.group(2) or "int", items))
    return out


def complete(path, text):
    """Ends the build where a header has reflected types or properties that were not read: they would be missing without a word."""
    s = strip(text)
    read = types(text)
    for what, there, found in (("UPROPERTY", len(re.findall(r"\bUPROPERTY\s*\(", s)), sum(len(t[4]) for t in read)),
                               ("type", len(HEAD.findall(s)), sum(t[0] != "IINTERFACE" for t in read)), ("UENUM", len(ENUM.findall(s)), len(enums(text)))):
        if there != found:
            raise SystemExit("%s: %d of its %d %ss could be read (reflect.py)" % (path, found, there, what))


def generated(path):
    with open(path, encoding="utf-8-sig") as f:
        text = f.read()
    complete(path, text)
    base = os.path.basename(path)[:-2]
    fid = "FID_" + re.sub(r"\W", "_", base)
    lines = ["// Written by reflect.py from %s. Do not edit." % os.path.basename(path), "#undef CURRENT_FILE_ID", "#define CURRENT_FILE_ID %s" % fid, ""]
    for name, under, items in enums(text):
        lines.append("enum class %s : %s;" % (name, under))
        lines.append("template <> struct TShimEnumNames<%s> { static constexpr bool Known = true; static constexpr FShimEnumName Names[] = { %s }; };"
                     % (name, ", ".join('{ "%s", %d }' % i for i in items)))
    for kind, name, parents, line, props, calls in types(text):
        body = []
        if kind in ("UCLASS", "UINTERFACE"):
            sup = parents[0] if parents else "UObject"
            body += ["public:", "using Super = %s;" % sup, "using ThisClass = %s;" % name,
                     "static UClass* StaticClass() { static UClass C(TEXT(\"%s\"), %s::StaticClass(), &ShimConstruct<%s>, { %s }); return &C; }" % (name[1:], sup, name, ", ".join(
                         "U%s::StaticClass()" % i[1:] for i in parents[1:] if i.startswith("I"))),
                     "virtual UClass* GetClass() const override { return StaticClass(); }"]
        elif kind == "IINTERFACE":
            body.append("public:")
            for fn, ret, args, const, _ in calls:
                names = ", ".join(re.search(r"(\w+)\s*$", a.split("=")[0]).group(1) for a in split(args))
                plain = ", ".join(a.split("=")[0].strip() for a in split(args))
                body.append("virtual %s %s_Implementation(%s)%s { return %s(); }" % (ret, fn, plain, " const" if const else "", ret))
                body.append("static %s Execute_%s(%sUObject* O_%s) { auto* I_ = Cast<%s>(O_); return I_ ? I_->%s_Implementation(%s) : %s(); }"
                            % (ret, fn, "const " if const else "", ", " + plain if plain else "", name, fn, names, ret))
        else:
            body += ["using ShimSuper = %s;" % (parents[0] if parents else "void"),
                     "static UScriptStruct* StaticStruct() { static UScriptStruct S(TEXT(\"%s\")); return &S; }" % name[1:]]
        if kind != "IINTERFACE":
            sup = "Super::VisitProperties(V_);" if kind != "USTRUCT" else ("%s::VisitProperties(V_);" % parents[0] if parents and parents[0] != "FTableRowBase" else "")
            visits = " ".join("V_.%s(\"%s\", %s);" % ("Bits" if bits else "Property", p, "[&]() -> bool { return %s; }, [&](bool B_) { %s = B_; }" % (p, p) if bits else p) for p, bits in props)
            if kind == "USTRUCT":
                body.append("template <typename V> void VisitProperties(V& V_) { %s %s }" % (sup, visits))
            else:
                body += ["template <typename V> void VisitProperties(V& V_) { %s %s }" % (sup, visits),
                         "virtual void ShimVisit(FShimPropertyVisitor& V_) override { VisitProperties(V_); }"]
        if kind in ("UCLASS", "UINTERFACE", "IINTERFACE"):
            body.append("private:")  # as Unreal leaves it
        else:
            body.append("public:")
        lines.append("#define %s_%d_GENERATED_BODY %s" % (fid, line, " \\\n\t".join(body)))
        lines.append("")
    return base, "\n".join(lines)


def main(out, *where):
    os.makedirs(out, exist_ok=True)
    n = 0
    for w in where:
        files = [w] if w.endswith(".h") else [os.path.join(d, f) for d, _, fs in os.walk(w) for f in fs if f.endswith(".h")]
        for p in files:
            with open(p, encoding="utf-8-sig") as f:
                if ".generated.h\"" not in f.read():
                    continue
            base, text = generated(p)
            target = os.path.join(out, base + ".generated.h")
            old = open(target, encoding="utf-8").read() if os.path.exists(target) else None
            if old != text:
                with open(target, "w", encoding="utf-8") as f:
                    f.write(text)
            n += 1
    print("reflected %d headers" % n)


if __name__ == "__main__":
    main(*sys.argv[1:])
