// Unreal's objects, components, actors and world, as far as RAMMS's robot components stand on them: enough to run a robot's
// controllers in a plain program. Written for this; none of it is Unreal's code. Everything runs on one thread, objects live
// until the program ends (or their world is dropped), and nothing is drawn.

#pragma once

// (Included at the end of CoreMinimal.h.)

#include <typeinfo>

class UObject;
class UClass;
class AActor;
class UWorld;
class UActorComponent;
class USceneComponent;
struct FShimPropertyVisitor;

/** What a property is set through (ShimImport.h): one call a property, by its name in the declaration. */
template <typename T, typename = void>
struct TShimImport;
struct FShimPropertyVisitor
{
	/** The text for a property of this name, or null for none given. */
	virtual const void* Find(const char* Name) = 0;
	virtual void		Unread(const char* Name, const char* Why) = 0;
	template <typename T>
	void Property(const char* Name, T& Value)
	{
		if (const void* Given = Find(Name))
		{
			if (!TShimImport<T>::From(Given, Value))
			{
				Unread(Name, "cannot be read");
			}
		}
	}
	template <typename G, typename S>
	void Bits(const char* Name, G&& Get, S&& Set)
	{
		bool B = Get();
		Property(Name, B);
		Set(B);
	}
	virtual ~FShimPropertyVisitor() = default;
};

class UClass
{
public:
	using FMake = UObject* (*)();
	UClass(const char* InName, UClass* InSuper, FMake InMake, std::initializer_list<UClass*> InInterfaces = {})
		: Name(InName), Super(InSuper), Make(InMake), Interfaces(InInterfaces) {}
	bool ImplementsInterface(const UClass* I) const
	{
		for (const UClass* K = this; K; K = K->Super)
		{
			if (std::find(K->Interfaces.begin(), K->Interfaces.end(), I) != K->Interfaces.end())
			{
				return true;
			}
		}
		return false;
	}
	FString GetName() const { return FString(Name); }
	FName	GetFName() const { return FName(Name); }
	FString GetPathName() const { return FString(Name); }
	UClass* GetSuperClass() const { return Super; }
	bool	IsChildOf(const UClass* C) const
	{
		for (const UClass* K = this; K; K = K->Super)
		{
			if (K == C)
			{
				return true;
			}
		}
		return false;
	}
	bool HasAnyClassFlags(int32) const { return false; }

	const char*			 Name;
	UClass*				 Super;
	FMake				 Make;
	std::vector<UClass*> Interfaces;
	UObject*			 Default = nullptr;
};
enum EClassFlags
{
	CLASS_Abstract = 1,
	CLASS_Deprecated = 2
};
template <typename T>
UObject* ShimConstruct()
{
	if constexpr (std::is_default_constructible_v<T> && !std::is_abstract_v<T>)
	{
		return new T();
	}
	else
	{
		return nullptr;
	}
}
class UScriptStruct
{
public:
	explicit UScriptStruct(const char* InName)
		: Name(InName) {}
	FString GetName() const { return FString(Name); }
	/** Whether two of the struct are the same, property by property: here, bit for bit of what is plain; a struct that is not is
	 *  never the same (what asks remembers a result as long as its input is the same). */
	template <typename T>
	static bool CompareScriptStruct(const T* A, const T* B, uint32)
	{
		if constexpr (std::is_trivially_copyable_v<T>)
		{
			return std::memcmp(A, B, sizeof(T)) == 0;
		}
		else
		{
			return false;
		}
	}
	const char* Name;
};
enum
{
	PPF_None = 0
};
inline bool IsInGameThread()
{
	return true;
}

enum EObjectFlags : uint32
{
	RF_NoFlags = 0,
	RF_ClassDefaultObject = 0x10,
	RF_ArchetypeObject = 0x20,
	RF_Transient = 0x40,
	RF_BeginDestroyed = 0x8000
};

/** The objects there are, by where they are, each with the number it was made with: what a weak pointer asks. */
inline std::unordered_map<const void*, uint32>& ShimLive()
{
	static auto* Live = new std::unordered_map<const void*, uint32>();
	return *Live;
}

class UObject
{
public:
	UObject() { ShimLive()[this] = Serial; }
	virtual ~UObject() { ShimLive().erase(this); }
	UObject(const UObject&) = delete;
	static UClass* StaticClass()
	{
		static UClass C("Object", nullptr, nullptr);
		return &C;
	}
	virtual UClass* GetClass() const { return StaticClass(); }
	FString			GetName() const { return ObjectName.ToString(); }
	FName			GetFName() const { return ObjectName; }
	virtual FString GetPathName() const { return GetName(); }
	virtual FString GetFullName() const { return GetName(); }
	bool			IsA(const UClass* C) const { return GetClass()->IsChildOf(C); }
	template <typename T>
	T* GetTypedOuter() const
	{
		for (UObject* O = Outer; O; O = O->Outer)
		{
			if (T* Hit = dynamic_cast<T*>(O))
			{
				return Hit;
			}
		}
		return nullptr;
	}
	template <typename T>
	bool IsA() const
	{
		return dynamic_cast<const T*>(this) != nullptr;
	}
	bool			HasAnyFlags(uint32 F) const { return (Flags & F) != 0; }
	bool			IsTemplate() const { return HasAnyFlags(RF_ClassDefaultObject | RF_ArchetypeObject); }
	UObject*		GetOuter() const { return Outer; }
	uint32			GetUniqueID() const { return Serial; }
	virtual void	PostInitProperties() {}
	virtual void	PostLoad() {}
	virtual void	BeginDestroy() {}
	virtual UWorld* GetWorld() const { return Outer ? Outer->GetWorld() : nullptr; }
	virtual void	ShimVisit(FShimPropertyVisitor&) {}
	template <typename V>
	void VisitProperties(V&)
	{
	}
	bool Modify(bool = true) { return false; }

	FName	 ObjectName;
	UObject* Outer = nullptr;
	uint32	 Flags = 0;
	uint32	 Serial = NextSerial++;

private:
	static inline uint32 NextSerial = 1;
};

inline bool IsValid(const UObject* O)
{
	return O != nullptr;
}
inline FString GetNameSafe(const UObject* O)
{
	return O ? O->GetName() : FString("None");
}
inline FString GetNameSafe(const UClass* C)
{
	return C ? C->GetName() : FString("None");
}
inline FString GetPathNameSafe(const UObject* O)
{
	return O ? O->GetPathName() : FString("None");
}
template <typename T, typename F>
T* Cast(F* O)
{
	return dynamic_cast<T*>(const_cast<std::remove_const_t<F>*>(O));
}
template <typename T, typename F>
const T* Cast(const F* O)
{
	return dynamic_cast<const T*>(O);
}
template <typename T, typename F>
T* CastChecked(F* O)
{
	return static_cast<T*>(O);
}
template <typename T>
T* NewObject(UObject* Outer = nullptr, FName Name = NAME_None, uint32 = 0)
{
	T* O = new T();
	O->Outer = Outer;
	O->ObjectName = Name.IsNone() ? FName(T::StaticClass()->Name) : Name;
	return O;
}
template <typename T>
T* NewObject(UObject* Outer, UClass* Class, FName Name = NAME_None, uint32 = 0)
{
	T* O = dynamic_cast<T*>(Class->Make());
	O->Outer = Outer;
	O->ObjectName = Name.IsNone() ? FName(Class->Name) : Name;
	return O;
}
template <typename T>
const T* GetDefault()
{
	UClass* C = T::StaticClass();
	if (!C->Default)
	{
		C->Default = new T();
		C->Default->Flags |= RF_ClassDefaultObject;
	}
	return static_cast<const T*>(C->Default);
}
template <typename T>
T* GetMutableDefault()
{
	return const_cast<T*>(GetDefault<T>());
}
struct FShimEnumName
{
	const char* Name;
	int64		Value;
};
/** An enum's names (the generated headers have one for each reflected enum class). */
template <typename E>
struct TShimEnumNames
{
	static constexpr bool Known = false;
};
struct FShimEnum
{
	bool		IsValidEnumValue(int64) const { return true; }
	FString		GetNameStringByValue(int64 V) const { return FString::Printf("%lld", V); }
	FString		GetNameStringByIndex(int32 V) const { return FString::Printf("%d", V); }
	int32		NumEnums() const { return 0; }
	int64		GetValueByIndex(int32 V) const { return V; }
	class FText GetDisplayNameTextByIndex(int32) const;
	class FText GetDisplayNameTextByValue(int64) const;
};
using UEnum_ = FShimEnum;
class UEnum : public FShimEnum
{
public:
	template <typename E>
	static FString GetValueAsString(E V)
	{
		return FString::Printf("%d", static_cast<int>(V));
	}
	template <typename E>
	static FString GetDisplayValueAsText(E V)
	{
		return GetValueAsString(V);
	}
};
template <typename E>
UEnum* StaticEnum()
{
	static UEnum Enum;
	return &Enum;
}

template <typename E>
class TEnumAsByte
{
public:
	TEnumAsByte() = default;
	TEnumAsByte(E V)
		: Value(static_cast<uint8>(V)) {}
	  operator E() const { return static_cast<E>(Value); }
	E GetValue() const { return static_cast<E>(Value); }

private:
	uint8 Value = 0;
};
template <typename E>
struct TShimImport<TEnumAsByte<E>, void>
{
	static bool From(const void*, TEnumAsByte<E>&) { return true; }
};

struct FColor
{
	uint8 R = 0, G = 0, B = 0, A = 255;
	constexpr FColor() = default;
	constexpr FColor(uint8 InR, uint8 InG, uint8 InB, uint8 InA = 255)
		: R(InR), G(InG), B(InB), A(InA) {}
	constexpr bool		operator==(const FColor& O) const { return R == O.R && G == O.G && B == O.B && A == O.A; }
	constexpr FColor	WithAlpha(uint8 N) const { return FColor(R, G, B, N); }
	static const FColor White, Black, Red, Green, Blue, Yellow, Cyan, Magenta, Orange, Purple, Silver, Emerald, Turquoise;
};
inline const FColor FColor::White(255, 255, 255), FColor::Black(0, 0, 0), FColor::Red(255, 0, 0), FColor::Green(0, 255, 0), FColor::Blue(0, 0, 255),
	FColor::Yellow(255, 255, 0), FColor::Cyan(0, 255, 255), FColor::Magenta(255, 0, 255), FColor::Orange(243, 156, 18), FColor::Purple(169, 7, 228),
	FColor::Silver(189, 195, 199), FColor::Emerald(46, 204, 113), FColor::Turquoise(26, 188, 156);
struct FLinearColor
{
	float R = 0.0f, G = 0.0f, B = 0.0f, A = 1.0f;
	constexpr FLinearColor() = default;
	constexpr FLinearColor(float InR, float InG, float InB, float InA = 1.0f)
		: R(InR), G(InG), B(InB), A(InA) {}
	FLinearColor(const FColor& C)
		: R(C.R / 255.0f), G(C.G / 255.0f), B(C.B / 255.0f), A(C.A / 255.0f) {}
	static const FLinearColor White, Black, Red, Green, Blue, Yellow, Gray, Transparent;
	FColor					  ToFColor(bool) const { return FColor(static_cast<uint8>(R * 255.0f), static_cast<uint8>(G * 255.0f), static_cast<uint8>(B * 255.0f), static_cast<uint8>(A * 255.0f)); }
};
inline const FLinearColor FLinearColor::White(1, 1, 1), FLinearColor::Black(0, 0, 0), FLinearColor::Red(1, 0, 0), FLinearColor::Green(0, 1, 0),
	FLinearColor::Blue(0, 0, 1), FLinearColor::Yellow(1, 1, 0), FLinearColor::Gray(0.5f, 0.5f, 0.5f), FLinearColor::Transparent(0, 0, 0, 0);
template <>
struct TShimImport<FColor, void>
{
	static bool From(const void*, FColor&) { return true; }
};
template <>
struct TShimImport<FLinearColor, void>
{
	static bool From(const void*, FLinearColor&) { return true; }
};

template <typename T>
struct TObjectPtr
{
	TObjectPtr() = default;
	TObjectPtr(std::nullptr_t) {}
	TObjectPtr(T* P)
		: Ptr(P) {}
	template <typename U, typename = std::enable_if_t<std::is_convertible_v<U*, T*>>>
	TObjectPtr(const TObjectPtr<U>& P)
		: Ptr(P.Get())
	{
	}
	T* Get() const { return Ptr; }
	T* operator->() const { return Ptr; }
	T& operator*() const { return *Ptr; }
	   operator T*() const { return Ptr; }
	T* Ptr = nullptr;
};
template <typename T, typename F>
T* Cast(const TObjectPtr<F>& O)
{
	return dynamic_cast<T*>(O.Get());
}
template <typename T>
bool IsValid(const TObjectPtr<T>& P)
{
	return P.Get() != nullptr;
}
template <typename T>
FString GetNameSafe(const TObjectPtr<T>& P)
{
	return GetNameSafe(static_cast<const UObject*>(P.Get()));
}
/** A pointer that knows when what it points at is gone. (By where the object is, which is where its UObject is: every class here has
 *  that for its first base. So T need not be a whole type.) */
template <typename T>
struct TWeakObjectPtr
{
	TWeakObjectPtr() = default;
	TWeakObjectPtr(std::nullptr_t) {}
	TWeakObjectPtr(T* P) { Set(P); }
	template <typename U, typename = std::enable_if_t<std::is_convertible_v<U*, T*>>>
	TWeakObjectPtr(const TWeakObjectPtr<U>& P)
	{
		Set(P.Get());
	}
	template <typename U, typename = std::enable_if_t<std::is_convertible_v<U*, T*>>>
	TWeakObjectPtr(const TObjectPtr<U>& P)
	{
		Set(P.Get());
	}
	bool IsValid(bool = false) const { return Get() != nullptr; }
	bool IsStale() const { return Ptr && !Get(); }
	T*	 Get(bool = false) const
	{
		if (!Ptr)
		{
			return nullptr;
		}
		const auto It = ShimLive().find(Ptr);
		return It != ShimLive().end() && It->second == Serial ? Ptr : nullptr;
	}
	T*				operator->() const { return Get(); }
	T&				operator*() const { return *Get(); }
	explicit		operator bool() const { return IsValid(); }
	void			Reset() { Set(nullptr); }
	TWeakObjectPtr& operator=(T* P)
	{
		Set(P);
		return *this;
	}
	friend bool operator==(const TWeakObjectPtr& A, const TWeakObjectPtr& B) { return A.Get() == B.Get(); }
	friend bool operator==(const TWeakObjectPtr& A, const T* B) { return A.Get() == B; }

private:
	void Set(T* P)
	{
		const auto It = P ? ShimLive().find(P) : ShimLive().end();
		Ptr = P;
		Serial = It != ShimLive().end() ? It->second : 0;
	}
	T*	   Ptr = nullptr;
	uint32 Serial = 0;
};
template <typename T>
class TSubclassOf
{
public:
	TSubclassOf() = default;
	TSubclassOf(UClass* C)
		: Class(C) {}
	UClass* Get() const { return Class; }
	UClass* operator*() const { return Class; }
			operator UClass*() const { return Class; }
	UClass* operator->() const { return Class; }

private:
	UClass* Class = nullptr;
};
template <typename T>
class TSoftObjectPtr
{
public:
	bool	IsNull() const { return true; }
	T*		Get() const { return nullptr; }
	T*		LoadSynchronous() const { return nullptr; }
	FString ToString() const { return FString(); }
};
template <typename T>
class TSoftClassPtr : public TSoftObjectPtr<T>
{
};
template <typename T>
class TScriptInterface
{
public:
	TScriptInterface() = default;
	TScriptInterface(UObject* O)
		: Object(O) {}
	UObject* GetObject() const { return Object; }
	T*		 GetInterface() const { return Object ? dynamic_cast<T*>(Object) : nullptr; }
	T*		 operator->() const { return GetInterface(); }
	explicit operator bool() const { return GetInterface() != nullptr; }
	UObject* Object = nullptr;
};
class UInterface : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("Interface", UObject::StaticClass(), nullptr);
		return &C;
	}
};

template <typename T>
class TPimplPtr
{
public:
	TPimplPtr() = default;
	TPimplPtr(std::nullptr_t) {}
	explicit TPimplPtr(std::shared_ptr<T> P)
		: Ptr(std::move(P)) {}
	TPimplPtr(TPimplPtr&&) = default;
	TPimplPtr& operator=(TPimplPtr&&) = default;
	TPimplPtr& operator=(std::nullptr_t)
	{
		Ptr.reset();
		return *this;
	}
	TPimplPtr(const TPimplPtr&) = delete;
	bool	 IsValid() const { return Ptr != nullptr; }
	explicit operator bool() const { return IsValid(); }
	T*		 Get() const { return Ptr.get(); }
	T&		 operator*() const { return *Ptr; }
	T*		 operator->() const { return Ptr.get(); }
	void	 Reset() { Ptr.reset(); }

private:
	std::shared_ptr<T> Ptr;
};
template <typename T, typename... Args>
TPimplPtr<T> MakePimpl(Args&&... A)
{
	return TPimplPtr<T>(std::make_shared<T>(static_cast<Args&&>(A)...));
}

struct FCriticalSection
{
	void Lock() {}
	void Unlock() {}
};
using FRWLock = FCriticalSection;
struct FScopeLock
{
	explicit FScopeLock(FCriticalSection*) {}
};

// --- Delegates ------------------------------------------------------------------

struct FDelegateHandle
{
	bool IsValid() const { return Id != 0; }
	void Reset() { Id = 0; }
	int	 Id = 0;
};
template <typename... Args>
class TShimMulticast
{
public:
	template <typename F>
	FDelegateHandle AddLambda(F&& Fn)
	{
		Calls.push_back({ ++Next, nullptr, {}, std::function<void(Args...)>(static_cast<F&&>(Fn)) });
		return FDelegateHandle{ Next };
	}
	template <typename O, typename C>
	FDelegateHandle AddUObject(O* Obj, void (C::*M)(Args...))
	{
		Calls.push_back({ ++Next, Obj, Bytes(M), [Obj, M](Args... A) { (static_cast<C*>(Obj)->*M)(A...); } });
		return FDelegateHandle{ Next };
	}
	template <typename O, typename C>
	void ShimAddDynamic(O* Obj, void (C::*M)(Args...))
	{
		AddUObject(Obj, M);
	}
	template <typename O, typename C>
	void ShimAddUnique(O* Obj, void (C::*M)(Args...))
	{
		ShimRemoveDynamic(Obj, M);
		AddUObject(Obj, M);
	}
	template <typename O, typename C>
	void ShimRemoveDynamic(O* Obj, void (C::*M)(Args...))
	{
		Drop([&](const FCall& C_) { return C_.Of == Obj && C_.Method == Bytes(M); });
	}
	void Remove(FDelegateHandle H)
	{
		Drop([&](const FCall& C) { return C.Id == H.Id; });
	}
	void RemoveAll(const void* Obj)
	{
		Drop([&](const FCall& C) { return C.Of == Obj; });
	}
	void Clear() { Calls.clear(); }
	bool IsBound() const { return !Calls.empty(); }
	void Broadcast(Args... A) const
	{
		for (const FCall& C : std::vector<FCall>(Calls))
		{
			C.Fn(A...);
		}
	}

private:
	/** Of and Method: the object and which of its functions, where it is one's. */
	struct FCall
	{
		int							 Id;
		const void*					 Of;
		std::string					 Method;
		std::function<void(Args...)> Fn;
	};
	template <typename M>
	static std::string Bytes(M Method)
	{
		return std::string(reinterpret_cast<const char*>(&Method), sizeof(Method));
	}
	template <typename F>
	void Drop(F&& If)
	{
		Calls.erase(std::remove_if(Calls.begin(), Calls.end(), If), Calls.end());
	}
	std::vector<FCall> Calls;
	int				   Next = 0;
};
#define AddDynamic(Obj, Fn) ShimAddDynamic(Obj, Fn)
#define AddUniqueDynamic(Obj, Fn) ShimAddUnique(Obj, Fn)
#define RemoveDynamic(Obj, Fn) ShimRemoveDynamic(Obj, Fn)
template <typename R, typename... Args>
class TShimDelegate
{
public:
	template <typename F>
	static TShimDelegate CreateLambda(F&& Fn)
	{
		TShimDelegate D;
		D.Fn = static_cast<F&&>(Fn);
		return D;
	}
	template <typename O, typename C>
	static TShimDelegate CreateUObject(O* Obj, R (C::*M)(Args...))
	{
		return CreateLambda([Obj, M](Args... A) -> R { return (static_cast<C*>(Obj)->*M)(A...); });
	}
	template <typename F>
	void BindLambda(F&& F_)
	{
		Fn = static_cast<F&&>(F_);
	}
	bool IsBound() const { return static_cast<bool>(Fn); }
	void Unbind() { Fn = nullptr; }
	R	 Execute(Args... A) const { return Fn(A...); }
	bool ExecuteIfBound(Args... A) const
	{
		if (!Fn)
		{
			return false;
		}
		Fn(A...);
		return true;
	}
	std::function<R(Args...)> Fn;
};
#define DECLARE_MULTICAST_DELEGATE(N) using N = TShimMulticast<>
#define DECLARE_MULTICAST_DELEGATE_OneParam(N, A) using N = TShimMulticast<A>
#define DECLARE_MULTICAST_DELEGATE_TwoParams(N, A, B) using N = TShimMulticast<A, B>
#define DECLARE_MULTICAST_DELEGATE_ThreeParams(N, A, B, C) using N = TShimMulticast<A, B, C>
#define DECLARE_EVENT_OneParam(O, N, A) using N = TShimMulticast<A>
#define DECLARE_DELEGATE(N) using N = TShimDelegate<void>
#define DECLARE_DELEGATE_OneParam(N, A) using N = TShimDelegate<void, A>
#define DECLARE_DELEGATE_TwoParams(N, A, B) using N = TShimDelegate<void, A, B>
#define DECLARE_DELEGATE_RetVal(R, N) using N = TShimDelegate<R>
#define DECLARE_DELEGATE_RetVal_OneParam(R, N, A) using N = TShimDelegate<R, A>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE(N) using N = TShimMulticast<>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(N, A, An) using N = TShimMulticast<A>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(N, A, An, B, Bn) using N = TShimMulticast<A, B>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE_ThreeParams(N, A, An, B, Bn, C, Cn) using N = TShimMulticast<A, B, C>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE_FourParams(N, A, An, B, Bn, C, Cn, D, Dn) using N = TShimMulticast<A, B, C, D>
#define DECLARE_DYNAMIC_MULTICAST_DELEGATE_FiveParams(N, A, An, B, Bn, C, Cn, D, Dn, E, En) using N = TShimMulticast<A, B, C, D, E>

// --- Words for a reader -----------------------------------------------------------

class FText
{
public:
	FText() = default;
	static FText FromString(const FString& S)
	{
		FText T;
		T.Words = S;
		return T;
	}
	static FText FromName(const FName& N) { return FromString(N.ToString()); }
	static FText AsCultureInvariant(const FString& S) { return FromString(S); }
	template <typename T>
	static FText AsNumber(T V)
	{
		return FromString(FString::Printf("%g", static_cast<double>(V)));
	}
	static FText GetEmpty() { return FText(); }
	template <typename... Args>
	static FText Format(const FText& Fmt, Args... A)
	{
		std::string Out = Fmt.Words.Str();
		int			i = 0;
		((Out = Put(Out, "{" + std::to_string(i++) + "}", Word(A))), ...);
		return FromString(FString(Out));
	}
	const FString& ToString() const { return Words; }
	bool		   IsEmpty() const { return Words.IsEmpty(); }
	bool		   EqualTo(const FText& O) const { return Words.Equals(O.Words); }

private:
	static std::string Word(const FText& T) { return T.Words.Str(); }
	static std::string Word(const FString& T) { return T.Str(); }
	template <typename T>
	static std::string Word(T V)
	{
		return AsNumber(V).Words.Str();
	}
	static std::string Put(std::string S, const std::string& What, const std::string& With)
	{
		for (std::size_t At = S.find(What); At != std::string::npos; At = S.find(What, At + With.size()))
		{
			S.replace(At, What.size(), With);
		}
		return S;
	}
	FString Words;
};
inline FText FShimEnum::GetDisplayNameTextByIndex(int32) const
{
	return FText();
}
inline FText FShimEnum::GetDisplayNameTextByValue(int64) const
{
	return FText();
}
#define NSLOCTEXT(NS, K, T) FText::FromString(FString(TEXT(T)))
#define LOCTEXT(K, T) FText::FromString(FString(TEXT(T)))
#define INVTEXT(T) FText::FromString(FString(TEXT(T)))
