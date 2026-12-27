// Enough of Unreal's automation tests to run RammsCore's own on what this folder builds (curb_tests.cpp).
#pragma once
#include "CoreMinimal.h"

enum class EAutomationTestFlags : uint32
{
	None = 0,
	EditorContext = 1,
	ClientContext = 2,
	ProductFilter = 4,
	EngineFilter = 8
};
constexpr EAutomationTestFlags operator|(EAutomationTestFlags A, EAutomationTestFlags B)
{
	return static_cast<EAutomationTestFlags>(static_cast<uint32>(A) | static_cast<uint32>(B));
}
constexpr EAutomationTestFlags EAutomationTestFlags_ApplicationContextMask = EAutomationTestFlags::EditorContext;

class FAutomationTestBase
{
public:
	FAutomationTestBase(const char* InName)
		: Name(InName)
	{
		All().push_back(this);
	}
	virtual ~FAutomationTestBase() = default;
	virtual bool RunTest(const FString& Parameters) = 0;

	static std::vector<FAutomationTestBase*>& All()
	{
		static std::vector<FAutomationTestBase*> Tests;
		return Tests;
	}

	void AddError(const FString& What) { Errors.push_back(What.Str()); }
	void AddWarning(const FString& What) { Infos.push_back(What.Str()); }
	void AddInfo(const FString& What) { Infos.push_back(What.Str()); }
	bool HasAnyErrors() const { return !Errors.empty(); }

	bool Say(bool bOk, const FString& What, const FString& Why)
	{
		if (!bOk)
		{
			AddError(What + ": " + Why);
		}
		return bOk;
	}
	bool TestTrue(const FString& What, bool b) { return Say(b, What, "expected true"); }
	bool TestFalse(const FString& What, bool b) { return Say(!b, What, "expected false"); }
	bool TestEqual(const FString& What, double A, double B, double Tolerance = 1e-4)
	{
		return Say(std::fabs(A - B) <= Tolerance, What, FString::Printf("expected %g, but it was %g", B, A));
	}
	bool TestNearlyEqual(const FString& What, double A, double B, double Tolerance = 1e-4) { return TestEqual(What, A, B, Tolerance); }
	bool TestEqual(const FString& What, const FString& A, const FString& B)
	{
		return Say(A == B, What, FString::Printf("expected '%s', but it was '%s'", *B, *A));
	}
	bool TestEqual(const FString& What, const char* A, const char* B) { return TestEqual(What, FString(A), FString(B)); }
	bool TestEqual(const FString& What, const FString& A, const char* B) { return TestEqual(What, A, FString(B)); }
	template <typename T, typename U, typename = std::enable_if_t<!(std::is_arithmetic_v<T> && std::is_arithmetic_v<U>)>>
	bool TestEqual(const FString& What, const T& A, const U& B)
	{
		return Say(A == B, What, "not equal");
	}
	template <typename T, typename U>
	bool TestNotEqual(const FString& What, const T& A, const U& B)
	{
		return Say(!(A == B), What, "equal");
	}
	template <typename T>
	bool TestNull(const FString& What, const T* P)
	{
		return Say(P == nullptr, What, "expected none");
	}
	template <typename T>
	bool TestNotNull(const FString& What, const T* P)
	{
		return Say(P != nullptr, What, "there is none");
	}
	bool TestLessThan(const FString& What, double A, double B) { return Say(A < B, What, FString::Printf("%g is not less than %g", A, B)); }
	bool TestGreaterThan(const FString& What, double A, double B) { return Say(A > B, What, FString::Printf("%g is not greater than %g", A, B)); }

	std::string				 Name;
	std::vector<std::string> Errors, Infos;
};

#define IMPLEMENT_SIMPLE_AUTOMATION_TEST(Class, PrettyName, Flags) \
	class Class : public FAutomationTestBase                       \
	{                                                              \
	public:                                                        \
		Class()                                                    \
			: FAutomationTestBase(PrettyName)                      \
		{                                                          \
		}                                                          \
		bool RunTest(const FString& Parameters) override;          \
	};                                                             \
	static Class Class##Instance;
