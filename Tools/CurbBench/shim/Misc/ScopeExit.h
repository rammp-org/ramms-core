#pragma once
template <typename F>
struct TShimScopeExit
{
	F Fn;
	~TShimScopeExit() { Fn(); }
};
struct FShimScopeExitMaker
{
	template <typename F>
	TShimScopeExit<F> operator+(F&& Fn) const
	{
		return TShimScopeExit<F>{ static_cast<F&&>(Fn) };
	}
};
#define SHIM_JOIN2(A, B) A##B
#define SHIM_JOIN(A, B) SHIM_JOIN2(A, B)
#define ON_SCOPE_EXIT const auto SHIM_JOIN(ScopeExit_, __LINE__) = FShimScopeExitMaker() + [&]()
