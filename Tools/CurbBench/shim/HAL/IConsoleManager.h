#pragma once
#include "CoreMinimal.h"

enum EConsoleVariableFlags : uint32
{
	ECVF_Default = 0,
	ECVF_Cheat = 1,
	ECVF_SetByMask = 0xff000000,
	ECVF_SetByConstructor = 0x00000000,
	ECVF_SetByCode = 0x0e000000,
	ECVF_SetByConsole = 0x0f000000
};

class IConsoleVariable;
/** What is called with one that has been set. */
struct FConsoleVariableDelegate
{
	static FConsoleVariableDelegate		   CreateLambda(std::function<void(IConsoleVariable*)> Do) { return { MoveTemp(Do) }; }
	std::function<void(IConsoleVariable*)> Do;
};

class IConsoleVariable
{
public:
	virtual ~IConsoleVariable() = default;
	virtual double GetNumber() const = 0;
	virtual void   SetNumber(double Value) = 0;
	/** From text; false where it is not one of its kind. */
	virtual bool SetText(const char* Text)
	{
		char*		 End = nullptr;
		const double V = std::strtod(Text, &End);
		if (End == Text || *End)
		{
			return false;
		}
		SetNumber(V);
		return true;
	}
	/** As it was at first. */
	virtual void Reset() = 0;
	float		 GetFloat() const { return static_cast<float>(GetNumber()); }
	int32		 GetInt() const { return static_cast<int32>(GetNumber()); }
	bool		 GetBool() const { return GetNumber() != 0.0; }
	uint32		 GetFlags() const { return ECVF_Default; }
	template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>>>
	void Set(T Value, EConsoleVariableFlags = ECVF_SetByCode)
	{
		SetNumber(static_cast<double>(Value));
	}
	void		SetOnChangedCallback(FConsoleVariableDelegate Delegate) { OnChanged = MoveTemp(Delegate); }
	std::string Name, Help;

protected:
	void Changed()
	{
		if (OnChanged.Do)
		{
			OnChanged.Do(this);
		}
	}
	FConsoleVariableDelegate OnChanged;
};

/** Every console variable there is, by name. */
class IConsoleManager
{
public:
	static IConsoleManager& Get()
	{
		static IConsoleManager Manager;
		return Manager;
	}
	IConsoleVariable* FindConsoleVariable(const char* Name) const
	{
		for (IConsoleVariable* V : Variables)
		{
			if (ShimCompareNoCase(V->Name.c_str(), Name) == 0)
			{
				return V;
			}
		}
		return nullptr;
	}
	/** One that is not a TAutoConsoleVariable; none where the name is taken. */
	template <typename T>
	IConsoleVariable* RegisterConsoleVariable(const char* Name, T Default, const char* Help, uint32 Flags = ECVF_Default);
	void			  UnregisterConsoleObject(IConsoleVariable* Variable, bool = true)
	{
		Variables.erase(std::remove(Variables.begin(), Variables.end(), Variable), Variables.end());
		Registered.erase(std::remove_if(Registered.begin(), Registered.end(), [&](const auto& One) { return One.get() == Variable; }), Registered.end());
	}
	std::vector<IConsoleVariable*> Variables;

private:
	std::vector<std::unique_ptr<IConsoleVariable>> Registered;
};

template <typename T>
class TAutoConsoleVariable : public IConsoleVariable
{
public:
	TAutoConsoleVariable(const char* InName, const T& Default, const char* InHelp, uint32 = ECVF_Default)
		: Value(Default), First(Default)
	{
		Name = InName;
		Help = InHelp;
		IConsoleManager::Get().Variables.push_back(this);
	}
	T				  GetValueOnAnyThread() const { return Value.load(std::memory_order_relaxed); }
	T				  GetValueOnGameThread() const { return GetValueOnAnyThread(); }
	IConsoleVariable* operator->() { return this; }
	IConsoleVariable* AsVariable() { return this; }
	double			  GetNumber() const override { return static_cast<double>(GetValueOnAnyThread()); }
	void			  SetNumber(double V) override { Put(static_cast<T>(V)); }
	void			  Reset() override { Put(First); }

private:
	void Put(T V)
	{
		Value.store(V, std::memory_order_relaxed);
		Changed();
	}
	std::atomic<T> Value;
	const T		   First;
};

template <typename T>
IConsoleVariable* IConsoleManager::RegisterConsoleVariable(const char* Name, T Default, const char* Help, uint32 Flags)
{
	if (FindConsoleVariable(Name))
	{
		return nullptr;
	}
	Registered.push_back(std::make_unique<TAutoConsoleVariable<T>>(Name, Default, Help, Flags)); // (it puts itself among the Variables)
	return Registered.back().get();
}

/** One that holds words. */
template <>
class TAutoConsoleVariable<FString> : public IConsoleVariable
{
public:
	TAutoConsoleVariable(const char* InName, const char* Default, const char* InHelp, uint32 = ECVF_Default)
		: Value(Default), First(Default)
	{
		Name = InName;
		Help = InHelp;
		IConsoleManager::Get().Variables.push_back(this);
	}
	FString			  GetValueOnAnyThread() const { return Value; }
	FString			  GetValueOnGameThread() const { return Value; }
	IConsoleVariable* operator->() { return this; }
	IConsoleVariable* AsVariable() { return this; }
	double			  GetNumber() const override { return FCString::Atod(*Value); }
	void			  SetNumber(double V) override { Value = FString::Printf("%g", V); }
	FString			  GetString() const { return Value; }
	bool			  SetText(const char* Text) override
	{
		Value = Text;
		return true;
	}
	void Reset() override { Value = First; }

	FString		  Value;
	const FString First;
};
