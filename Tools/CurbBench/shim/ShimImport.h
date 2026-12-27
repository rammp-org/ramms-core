// Properties from text: Unreal's own export text ("(DriveSpeed=45.000000,Gait=PerWheel,Legs=((Name=\"front_left\"),...))") and
// JSON, both read into one tree, and the tree into a component, a struct or a data table's row by the names of its properties
// (the generated headers' VisitProperties).
#pragma once
#include "CoreMinimal.h"

/** A value by its name. (No std::pair: to know what it can do, that asks what a value can, whose fields are pairs.) */
template <typename T>
struct TShimNamed
{
	std::string first;
	T			second;

	TShimNamed(std::string Name, T Value)
		: first(std::move(Name)), second(std::move(Value)) {}
};

/** A value as text has it: a word (quoted or not), a list, or fields by name. */
struct FShimValue
{
	enum class EKind
	{
		None,
		Word,
		List,
		Fields
	};
	EKind								Kind = EKind::None;
	std::string							Word;
	std::vector<FShimValue>				Items;
	std::vector<TShimNamed<FShimValue>> Fields;

	const FShimValue* Field(const char* Name) const
	{
		for (const auto& F : Fields)
		{
			if (ShimCompareNoCase(F.first.c_str(), Name) == 0)
			{
				return &F.second;
			}
		}
		return nullptr;
	}
	/** A name as no spelling of it changes: drive_speed, DriveSpeed and (a flag's) bDriveSpeed are one. */
	static std::string Plain(const std::string& Name)
	{
		std::string Out;
		for (std::size_t i = Name.size() > 1 && Name[0] == 'b' && std::isupper(static_cast<unsigned char>(Name[1])) ? 1 : 0; i < Name.size(); ++i)
		{
			if (Name[i] != '_')
			{
				Out += static_cast<char>(std::tolower(static_cast<unsigned char>(Name[i])));
			}
		}
		return Out;
	}

	/** Unreal's export text. False where it is cut short, or goes on past its value: what there is of it is in Out. */
	static bool FromExport(const std::string& Text, FShimValue& Out)
	{
		std::size_t At = 0;
		bool		bWhole = true;
		Out = Export(Text, At, bWhole);
		Skip(Text, At);
		return bWhole && At >= Text.size();
	}
	static bool FromJson(const std::string& Text, FShimValue& Out)
	{
		std::size_t At = 0;
		return Json(Text, At, Out);
	}

private:
	static void Skip(const std::string& S, std::size_t& At)
	{
		while (At < S.size() && std::isspace(static_cast<unsigned char>(S[At])))
		{
			++At;
		}
	}
	static std::string Quoted(const std::string& S, std::size_t& At)
	{
		std::string Out;
		for (++At; At < S.size() && S[At] != '"'; ++At)
		{
			if (S[At] == '\\' && At + 1 < S.size())
			{
				++At;
				if (S[At] == 'u' && At + 4 < S.size())
				{
					const long C = std::strtol(S.substr(At + 1, 4).c_str(), nullptr, 16);
					Out += C < 128 ? static_cast<char>(C) : '?';
					At += 4;
					continue;
				}
				Out += S[At] == 'n' ? '\n' : S[At] == 't' ? '\t'
					: S[At] == 'r'						  ? '\r'
														  : S[At];
				continue;
			}
			Out += S[At];
		}
		++At;
		return Out;
	}
	static FShimValue Export(const std::string& S, std::size_t& At, bool& bWhole)
	{
		FShimValue V;
		Skip(S, At);
		if (At < S.size() && S[At] == '(')
		{
			++At;
			V.Kind = EKind::List;
			Skip(S, At);
			while (At < S.size() && S[At] != ')')
			{
				// A field where a name and an = come first, else an item.
				std::size_t End = At;
				while (End < S.size() && (std::isalnum(static_cast<unsigned char>(S[End])) || S[End] == '_'))
				{
					++End;
				}
				if (End > At && End < S.size() && S[End] == '=')
				{
					V.Kind = EKind::Fields;
					std::string Name = S.substr(At, End - At);
					At = End + 1;
					V.Fields.emplace_back(std::move(Name), Export(S, At, bWhole));
				}
				else
				{
					V.Items.push_back(Export(S, At, bWhole));
				}
				Skip(S, At);
				if (At < S.size() && S[At] == ',')
				{
					++At;
				}
				Skip(S, At);
			}
			bWhole = bWhole && At < S.size(); // (no bracket to close it)
			++At;
			return V;
		}
		V.Kind = EKind::Word;
		if (At < S.size() && S[At] == '"')
		{
			V.Word = Quoted(S, At);
			return V;
		}
		// (A text's NSLOCTEXT("a", "b", "c") is one word, commas, brackets and all.)
		int Depth = 0;
		while (At < S.size() && (Depth > 0 || (S[At] != ',' && S[At] != ')')))
		{
			const std::size_t From = At;
			if (S[At] == '"')
			{
				Quoted(S, At);
			}
			else
			{
				Depth += S[At] == '(' ? 1 : S[At] == ')' ? -1
														 : 0;
				++At;
			}
			V.Word += S.substr(From, std::min(At, S.size()) - From);
		}
		bWhole = bWhole && Depth == 0;
		return V;
	}
	static bool Json(const std::string& S, std::size_t& At, FShimValue& V)
	{
		V = FShimValue();
		Skip(S, At);
		if (At >= S.size())
		{
			return false;
		}
		if (S[At] == '"')
		{
			V.Kind = EKind::Word;
			V.Word = Quoted(S, At);
			return true;
		}
		if (S[At] == '[' || S[At] == '{')
		{
			const bool bFields = S[At] == '{';
			const char Close = bFields ? '}' : ']';
			V.Kind = bFields ? EKind::Fields : EKind::List;
			for (++At, Skip(S, At); At < S.size() && S[At] != Close; Skip(S, At))
			{
				if (S[At] == ',')
				{
					++At;
					continue;
				}
				FShimValue Item;
				if (bFields)
				{
					std::string Name = Quoted(S, At);
					Skip(S, At);
					if (At >= S.size() || S[At] != ':')
					{
						return false;
					}
					++At;
					if (!Json(S, At, Item))
					{
						return false;
					}
					V.Fields.emplace_back(std::move(Name), std::move(Item));
				}
				else
				{
					if (!Json(S, At, Item))
					{
						return false;
					}
					V.Items.push_back(std::move(Item));
				}
			}
			return At++ < S.size(); // (cut short: no bracket to close it)
		}
		V.Kind = EKind::Word;
		while (At < S.size() && S[At] != ',' && S[At] != ']' && S[At] != '}' && !std::isspace(static_cast<unsigned char>(S[At])))
		{
			V.Word += S[At++];
		}
		if (V.Word == "null")
		{
			V = FShimValue();
		}
		return true;
	}
};

/** Every property of a struct from fields; what was given and not known, and what could not be read, is kept for a message. */
struct FShimFieldVisitor : FShimPropertyVisitor
{
	explicit FShimFieldVisitor(const FShimValue& V)
	{
		for (const auto& F : V.Fields)
		{
			Given[FShimValue::Plain(F.first)] = &F.second;
		}
	}
	const void* Find(const char* Name) override
	{
		const auto It = Given.find(FShimValue::Plain(Name));
		if (It == Given.end())
		{
			return nullptr;
		}
		Taken.insert(It->first);
		return It->second;
	}
	void					 Unread(const char* Name, const char* Why) override { Problems.push_back(std::string(Name) + " " + Why); }
	std::vector<std::string> Unknown() const
	{
		std::vector<std::string> Out;
		for (const auto& G : Given)
		{
			if (!Taken.count(G.first))
			{
				Out.push_back(G.first);
			}
		}
		return Out;
	}
	std::map<std::string, const FShimValue*> Given;
	std::unordered_set<std::string>			 Taken;
	std::vector<std::string>				 Problems;
};

/** An object a property names (a data table, another component): found by whoever loads the robot. */
inline std::function<UObject*(const FShimValue&)> ShimFindObject;

template <typename T, typename>
struct TShimImport
{
	static bool From(const void* Given, T& Out) { return Read(*static_cast<const FShimValue*>(Given), Out); }
	/** What a dump from the editor wraps a value in: {"struct": ..., "text": export text}, {"enum": ..., "name": ...}. */
	static bool Read(const FShimValue& V, T& Out)
	{
		if (const FShimValue* Text = V.Kind == FShimValue::EKind::Fields && V.Field("struct") ? V.Field("text") : nullptr)
		{
			FShimValue Whole;
			return FShimValue::FromExport(Text->Word, Whole) && Read(Whole, Out);
		}
		if constexpr (std::is_same_v<T, bool>)
		{
			if (V.Kind != FShimValue::EKind::Word)
			{
				return false;
			}
			char*		 End = nullptr;
			const double X = std::strtod(V.Word.c_str(), &End);
			const bool	 bNumber = End != V.Word.c_str() && *End == 0;
			Out = bNumber ? X != 0.0 : ShimCompareNoCase(V.Word.c_str(), "true") == 0;
			return bNumber || Out || ShimCompareNoCase(V.Word.c_str(), "false") == 0;
		}
		else if constexpr (std::is_arithmetic_v<T>)
		{
			char*		 End = nullptr;
			const double X = std::strtod(V.Word.c_str(), &End);
			if (V.Kind != FShimValue::EKind::Word || End == V.Word.c_str() || *End || !std::isfinite(X))
			{
				return false;
			}
			if constexpr (std::is_integral_v<T>)
			{
				if (X != std::floor(X) || X < static_cast<double>(std::numeric_limits<T>::lowest()) || X > static_cast<double>(std::numeric_limits<T>::max()))
				{
					return false;
				}
			}
			Out = static_cast<T>(X);
			return true;
		}
		else if constexpr (std::is_enum_v<T>)
		{
			const FShimValue* Name = V.Kind == FShimValue::EKind::Fields ? V.Field("name") : &V;
			if (!Name || Name->Kind != FShimValue::EKind::Word)
			{
				return false;
			}
			std::string Word = Name->Word;
			if (const std::size_t At = Word.rfind("::"); At != std::string::npos)
			{
				Word = Word.substr(At + 2);
			}
			if constexpr (TShimEnumNames<T>::Known)
			{
				for (const FShimEnumName& N : TShimEnumNames<T>::Names)
				{
					if (FShimValue::Plain(N.Name) == FShimValue::Plain(Word))
					{
						Out = static_cast<T>(N.Value);
						return true;
					}
				}
			}
			return false;
		}
		else if constexpr (std::is_same_v<T, FName>)
		{
			Out = FName(V.Word.c_str());
			return V.Kind == FShimValue::EKind::Word || V.Kind == FShimValue::EKind::None;
		}
		else if constexpr (std::is_same_v<T, FString>)
		{
			Out = FString(V.Word);
			return V.Kind == FShimValue::EKind::Word;
		}
		else if constexpr (std::is_same_v<T, FText>)
		{
			Out = FText::FromString(FString(V.Word));
			return true;
		}
		else if constexpr (std::is_same_v<T, FColor> || std::is_same_v<T, FLinearColor>)
		{
			// (Fields that are not there stay as they are.)
			const FShimValue *R = V.Field("R"), *G = V.Field("G"), *B = V.Field("B"), *A = V.Field("A");
			using C = decltype(Out.R);
			return (R || G || B) && (!R || TShimImport<C>::Read(*R, Out.R)) && (!G || TShimImport<C>::Read(*G, Out.G)) && (!B || TShimImport<C>::Read(*B, Out.B))
				&& (!A || TShimImport<C>::Read(*A, Out.A));
		}
		else if constexpr (std::is_same_v<T, FVector2D> || std::is_same_v<T, FVector>)
		{
			const FShimValue* X = V.Field("X");
			const FShimValue* Y = V.Field("Y");
			if (!X || !Y || !TShimImport<double>::Read(*X, Out.X) || !TShimImport<double>::Read(*Y, Out.Y))
			{
				return false;
			}
			if constexpr (std::is_same_v<T, FVector>)
			{
				const FShimValue* Z = V.Field("Z");
				return Z && TShimImport<double>::Read(*Z, Out.Z);
			}
			return true;
		}
		else
		{
			return More(V, Out, 0);
		}
	}

private:
	template <typename U>
	static auto More(const FShimValue& V, U& Out, int) -> decltype(Out.VisitProperties(std::declval<FShimPropertyVisitor&>()), bool())
	{
		if (V.Kind != FShimValue::EKind::Fields)
		{
			return V.Kind == FShimValue::EKind::List && V.Items.empty(); // "()": all as it was
		}
		FShimFieldVisitor	  Each(V);
		FShimPropertyVisitor& Visitor = Each;
		Out.VisitProperties(Visitor);
		return Each.Problems.empty() && Each.Unknown().empty();
	}
	template <typename E, typename A>
	static bool More(const FShimValue& V, TArray<E, A>& Out, int)
	{
		if (V.Kind != FShimValue::EKind::List)
		{
			return V.Kind == FShimValue::EKind::None || V.Word.empty();
		}
		Out.Reset();
		bool bAll = true;
		for (const FShimValue& Item : V.Items)
		{
			E X{};
			bAll = TShimImport<E>::Read(Item, X) && bAll;
			Out.Add(MoveTemp(X));
		}
		return bAll;
	}
	template <typename E>
	static bool More(const FShimValue& V, TObjectPtr<E>& Out, int)
	{
		// (By its first base, which every object here has first: E need not be a whole type where this is read.)
		Out = ShimFindObject ? reinterpret_cast<E*>(ShimFindObject(V)) : nullptr;
		return V.Kind == FShimValue::EKind::None || Out != nullptr;
	}
	/** Of no kind known here (a delegate, a class, a brush): left as it is. */
	template <typename U>
	static bool More(const FShimValue& V, U&, long)
	{
		return V.Kind == FShimValue::EKind::None || (V.Kind == FShimValue::EKind::Fields && V.Field("other"));
	}
};
