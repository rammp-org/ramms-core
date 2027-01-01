// The part of Unreal's Core that RammsCore's curb code is written in, on the
// C++ standard library: enough to compile Private/Curb's planner, executor and
// their tests without Unreal. Written for this; none of it is Unreal's code.
// It keeps Unreal's meaning where the curb code leans on it (strings compare
// without case, a new number in an array is 0, a vector too short to normalize
// is zero), and leaves out what that code does not use.
//
// Two differences, on purpose. TCHAR is char. And ParallelFor and tasks run on
// the calling thread (Async/ParallelFor.h, Tasks/Task.h): the bench plans one
// crossing per core, rather than one crossing on many.

#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// --- What Unreal's build and its header tool take care of ---------------------

/** What Unreal stops the editor on (a check, an index out of an array) is an exception here, in every build: a crossing that runs into
 *  one ends as an error of its own, and never goes on with what it read. */
[[noreturn]] inline void ShimWrong(const char* What, const char* File, int Line)
{
	const std::string Path(File);
	throw std::logic_error("check failed: " + std::string(What) + " (" + Path.substr(Path.find_last_of("/\\") + 1) + ":" + std::to_string(Line) + ")");
}
#define SHIM_CHECK(X) ((X) ? static_cast<void>(0) : ShimWrong(#X, __FILE__, __LINE__))

#define WITH_DEV_AUTOMATION_TESTS 1
#define WITH_EDITOR 0
#define UE_BUILD_SHIPPING 0
#define ENABLE_DRAW_DEBUG 0
#define RAMMSCORE_API

#define UCLASS(...)
#define USTRUCT(...)
#define ENUM_CLASS_FLAGS(Enum)                                                                                           \
	inline Enum& operator|=(Enum& A, Enum B)                                                                             \
	{                                                                                                                    \
		return A = static_cast<Enum>(static_cast<__underlying_type(Enum)>(A) | static_cast<__underlying_type(Enum)>(B)); \
	}                                                                                                                    \
	inline Enum& operator&=(Enum& A, Enum B)                                                                             \
	{                                                                                                                    \
		return A = static_cast<Enum>(static_cast<__underlying_type(Enum)>(A) & static_cast<__underlying_type(Enum)>(B)); \
	}                                                                                                                    \
	inline constexpr Enum operator|(Enum A, Enum B)                                                                      \
	{                                                                                                                    \
		return static_cast<Enum>(static_cast<__underlying_type(Enum)>(A) | static_cast<__underlying_type(Enum)>(B));     \
	}                                                                                                                    \
	inline constexpr Enum operator&(Enum A, Enum B)                                                                      \
	{                                                                                                                    \
		return static_cast<Enum>(static_cast<__underlying_type(Enum)>(A) & static_cast<__underlying_type(Enum)>(B));     \
	}                                                                                                                    \
	inline constexpr Enum operator~(Enum A)                                                                              \
	{                                                                                                                    \
		return static_cast<Enum>(~static_cast<__underlying_type(Enum)>(A));                                              \
	}
template <typename Enum>
constexpr bool EnumHasAnyFlags(Enum Flags, Enum Contains)
{
	return (static_cast<__underlying_type(Enum)>(Flags) & static_cast<__underlying_type(Enum)>(Contains)) != 0;
}
#define UENUM(...)
#define UINTERFACE(...)
#define UPROPERTY(...)
#define UFUNCTION(...)
#define UMETA(...)
#define SHIM_BODY_(A, B, C, D) A##B##C##D
#define SHIM_BODY(A, B, C, D) SHIM_BODY_(A, B, C, D)
#define GENERATED_BODY(...) SHIM_BODY(CURRENT_FILE_ID, _, __LINE__, _GENERATED_BODY)
#define GENERATED_UCLASS_BODY(...) GENERATED_BODY()

#define FORCEINLINE inline
#define FORCENOINLINE
#define TEXT(X) X
#define check(X) SHIM_CHECK(X)
#define checkf(X, ...) SHIM_CHECK(X)
#define ensure(X) (!!(X))
#define ensureMsgf(X, ...) (!!(X))
#define UTF8_TO_TCHAR(S) (S)
#define TCHAR_TO_UTF8(S) (S)
#define TCHAR_TO_ANSI(S) (S)
#define ANSI_TO_TCHAR(S) (S)
#define THIRD_PARTY_INCLUDES_START
#define THIRD_PARTY_INCLUDES_END
#define UE_ARRAY_COUNT(A) (sizeof(A) / sizeof((A)[0]))
/** What is logged goes to stderr, as far as GShimLog lets it: 0 nothing, 1 errors, 2 warnings, 3 display, 4 all. */
#define UE_LOG(Category, Verbosity, Format, ...)                                        \
	do                                                                                  \
	{                                                                                   \
		if (ShimLogLevel::Verbosity <= GShimLog)                                        \
		{                                                                               \
			ShimLogLine(#Category, FString::Printf(Format __VA_OPT__(, ) __VA_ARGS__)); \
		}                                                                               \
	}                                                                                   \
	while (false)
#define UE_CLOG(When, Category, Verbosity, Format, ...)         \
	do                                                          \
	{                                                           \
		if (When)                                               \
		{                                                       \
			UE_LOG(Category, Verbosity, Format, ##__VA_ARGS__); \
		}                                                       \
	}                                                           \
	while (false)
#define DEFINE_LOG_CATEGORY_STATIC(...) static_assert(true)
#define DECLARE_LOG_CATEGORY_EXTERN(...) static_assert(true)
#define UE_PI (3.1415926535897932)
#define UE_DOUBLE_PI (3.141592653589793238462643383279502884197169399)
#define UE_TWO_PI (6.2831853071795865)
#define UE_DOUBLE_TWO_PI (2.0 * UE_DOUBLE_PI)
#define UE_HALF_PI (1.57079632679489661923)
#define UE_DOUBLE_SQRT_2 (1.4142135623730950488016887242097)
#define UE_DOUBLE_EULERS_NUMBER (2.71828182845904523536)
#define UE_SMALL_NUMBER (1.e-8f)
#define UE_KINDA_SMALL_NUMBER (1.e-4f)
#define UE_DOUBLE_SMALL_NUMBER (1.e-8)
#define UE_DOUBLE_KINDA_SMALL_NUMBER (1.e-4)
#define UE_BIG_NUMBER (3.4e+38f)
#define BIG_NUMBER UE_BIG_NUMBER
#define SMALL_NUMBER UE_SMALL_NUMBER
#define KINDA_SMALL_NUMBER UE_KINDA_SMALL_NUMBER
#define PI UE_PI
#define UE_SOURCE_LOCATION ""

using int8 = std::int8_t;
using int16 = std::int16_t;
using int32 = std::int32_t;
using int64 = long long;
using uint8 = std::uint8_t;
using uint16 = std::uint16_t;
using uint32 = std::uint32_t;
using uint64 = unsigned long long;
using SIZE_T = std::size_t;
using TCHAR = char;

constexpr int32	 INDEX_NONE = -1;
constexpr uint64 MAX_uint64 = ~0ull;
constexpr uint32 MAX_uint32 = ~0u;
constexpr int32	 MAX_int32 = 0x7fffffff;

enum class EAllowShrinking : uint8
{
	No,
	Yes
};
enum EForceInit
{
	ForceInit,
	ForceInitToZero
};

template <typename T>
struct TNumericLimits
{
	static constexpr T Max() { return std::numeric_limits<T>::max(); }
	static constexpr T Min() { return std::numeric_limits<T>::min(); }
	static constexpr T Lowest() { return std::numeric_limits<T>::lowest(); }
};

template <typename T>
constexpr std::remove_reference_t<T>&& MoveTemp(T&& V) noexcept
{
	return static_cast<std::remove_reference_t<T>&&>(V);
}
template <typename T>
constexpr T&& Forward(std::remove_reference_t<T>& V) noexcept
{
	return static_cast<T&&>(V);
}
template <typename T>
void Swap(T& A, T& B)
{
	std::swap(A, B);
}

template <typename T>
struct TGuardValue
{
	TGuardValue(T& InRef, const T& New)
		: Ref(InRef), Was(InRef)
	{
		Ref = New;
	}
	~TGuardValue() { Ref = Was; }
	TGuardValue(const TGuardValue&) = delete;
	TGuardValue& operator=(const TGuardValue&) = delete;

private:
	T& Ref;
	T  Was;
};

struct FMemory
{
	static int32 Memcmp(const void* A, const void* B, std::size_t N) { return std::memcmp(A, B, N); }
	static void* Memcpy(void* To, const void* From, std::size_t N) { return std::memcpy(To, From, N); }
	static void	 Memzero(void* To, std::size_t N) { std::memset(To, 0, N); }
};

// --- Numbers --------------------------------------------------------------------

struct FVector2D;
struct FMath
{
	template <typename A, typename B>
	using TCommon = std::common_type_t<A, B>;

	template <typename A, typename B>
	static constexpr TCommon<A, B> Max(const A& X, const B& Y)
	{
		return static_cast<TCommon<A, B>>(Y) < static_cast<TCommon<A, B>>(X) ? static_cast<TCommon<A, B>>(X) : static_cast<TCommon<A, B>>(Y);
	}
	template <typename A, typename B>
	static constexpr TCommon<A, B> Min(const A& X, const B& Y)
	{
		return static_cast<TCommon<A, B>>(X) < static_cast<TCommon<A, B>>(Y) ? static_cast<TCommon<A, B>>(X) : static_cast<TCommon<A, B>>(Y);
	}
	template <typename T>
	static constexpr T Max3(const T& A, const T& B, const T& C)
	{
		return Max(Max(A, B), C);
	}
	template <typename T>
	static constexpr T Min3(const T& A, const T& B, const T& C)
	{
		return Min(Min(A, B), C);
	}
	template <typename T, typename L, typename H>
	static constexpr std::common_type_t<T, L, H> Clamp(const T& X, const L& Lo, const H& Hi)
	{
		return Max(Min(X, Hi), Lo);
	}
	template <typename T>
	static constexpr T Abs(const T& X)
	{
		return X < T(0) ? -X : X;
	}
	static double Abs(double X) { return std::fabs(X); }
	static float  Abs(float X) { return std::fabs(X); }
	template <typename T>
	static constexpr T Sign(const T& X)
	{
		return X > T(0) ? T(1) : (X < T(0) ? T(-1) : T(0));
	}
	template <typename T>
	static constexpr T Square(const T& X)
	{
		return X * X;
	}
	template <typename T, typename U>
	static constexpr T Lerp(const T& A, const T& B, const U& Alpha)
	{
		return static_cast<T>(A + Alpha * (B - A));
	}
	static constexpr double Lerp(double A, double B, double Alpha) { return A + Alpha * (B - A); }

	template <typename T>
	using TReal = std::conditional_t<std::is_same_v<T, float>, float, double>;
#define SHIM_MATH_1(Name, Fn)                \
	template <typename T>                    \
	static TReal<T> Name(T X)                \
	{                                        \
		return Fn(static_cast<TReal<T>>(X)); \
	}
	SHIM_MATH_1(Sqrt, std::sqrt)
	SHIM_MATH_1(Sin, std::sin)
	SHIM_MATH_1(Cos, std::cos)
	SHIM_MATH_1(Tan, std::tan)
	SHIM_MATH_1(Atan, std::atan)
	SHIM_MATH_1(Exp, std::exp)
	SHIM_MATH_1(Loge, std::log)
	SHIM_MATH_1(FloorToDouble, std::floor)
	SHIM_MATH_1(CeilToDouble, std::ceil)
#undef SHIM_MATH_1
	template <typename T>
	static TReal<T> Asin(T X)
	{
		return std::asin(Clamp(static_cast<TReal<T>>(X), TReal<T>(-1), TReal<T>(1)));
	}
	template <typename T>
	static TReal<T> Acos(T X)
	{
		return std::acos(Clamp(static_cast<TReal<T>>(X), TReal<T>(-1), TReal<T>(1)));
	}
	template <typename A, typename B>
	static TReal<TCommon<A, B>> Atan2(A Y, B X)
	{
		using R = TReal<TCommon<A, B>>;
		return std::atan2(static_cast<R>(Y), static_cast<R>(X));
	}
	template <typename A, typename B>
	static TReal<TCommon<A, B>> Pow(A X, B Y)
	{
		using R = TReal<TCommon<A, B>>;
		return std::pow(static_cast<R>(X), static_cast<R>(Y));
	}
	static double RoundToDouble(double X)
	{
		return std::floor(X + 0.5);
	}
	static int32 FloorToInt(double X)
	{
		return static_cast<int32>(std::floor(X));
	}
	static int32 CeilToInt(double X)
	{
		return static_cast<int32>(std::ceil(X));
	}
	static int32 RoundToInt(double X)
	{
		return static_cast<int32>(std::floor(X + 0.5));
	}
	static int32 FloorToInt32(double X)
	{
		return FloorToInt(X);
	}
	static int32 CeilToInt32(double X)
	{
		return CeilToInt(X);
	}
	static int32 RoundToInt32(double X)
	{
		return RoundToInt(X);
	}
	static int32 TruncToInt(double X)
	{
		return static_cast<int32>(X);
	}
	static double Fmod(double X, double Y)
	{
		return std::fabs(Y) <= 1e-8 ? 0.0 : std::fmod(X, Y);
	}

	template <typename T>
	static constexpr TReal<T> DegreesToRadians(T X)
	{
		return static_cast<TReal<T>>(X) * static_cast<TReal<T>>(UE_DOUBLE_PI / 180.0);
	}
	template <typename T>
	static constexpr TReal<T> RadiansToDegrees(T X)
	{
		return static_cast<TReal<T>>(X) * static_cast<TReal<T>>(180.0 / UE_DOUBLE_PI);
	}
	template <typename A, typename B>
	static bool IsNearlyEqual(A X, B Y, double Tolerance = 1e-8)
	{
		return std::fabs(static_cast<double>(X) - static_cast<double>(Y)) <= Tolerance;
	}
	template <typename A>
	static bool IsNearlyZero(A X, double Tolerance = 1e-8)
	{
		return std::fabs(static_cast<double>(X)) <= Tolerance;
	}
	static bool IsFinite(double X)
	{
		return std::isfinite(X);
	}
	static bool IsNaN(double X)
	{
		return std::isnan(X);
	}
	static double UnwindRadians(double A)
	{
		while (A > UE_DOUBLE_PI)
		{
			A -= 2.0 * UE_DOUBLE_PI;
		}
		while (A < -UE_DOUBLE_PI)
		{
			A += 2.0 * UE_DOUBLE_PI;
		}
		return A;
	}
	static double UnwindDegrees(double A)
	{
		while (A > 180.0)
		{
			A -= 360.0;
		}
		while (A < -180.0)
		{
			A += 360.0;
		}
		return A;
	}
	static double FindDeltaAngleDegrees(double From, double To)
	{
		return UnwindDegrees(To - From);
	}
	static double Frac(double X)
	{
		return X - std::floor(X);
	}
	template <typename T, typename U>
	static T FInterpTo(T Current, T Target, U DeltaTime, U Speed)
	{
		if (Speed <= 0)
		{
			return Target;
		}
		const T Dist = Target - Current;
		return Square(Dist) < 1.e-8f ? Target : Current + Dist * Clamp<T>(static_cast<T>(DeltaTime * Speed), T(0), T(1));
	}
	template <typename T, typename U>
	static T FInterpConstantTo(T Current, T Target, U DeltaTime, U Speed)
	{
		const T Dist = Target - Current;
		return Square(Dist) < 1.e-8f ? Target : Current + Clamp<T>(Dist, static_cast<T>(-Speed * DeltaTime), static_cast<T>(Speed * DeltaTime));
	}
	static double GetMappedRangeValueClamped(const FVector2D& In, const FVector2D& Out, double V);
	static bool	  IsWithinInclusive(double X, double Lo, double Hi)
	{
		return X >= Lo && X <= Hi;
	}
	static int32 CountBits(uint64 V)
	{
		return static_cast<int32>(std::popcount(static_cast<std::uint64_t>(V)));
	}
	static double SmoothStep(double A, double B, double X)
	{
		if (X < A)
		{
			return 0.0;
		}
		if (X >= B)
		{
			return 1.0;
		}
		const double U = (X - A) / (B - A);
		return U * U * (3.0 - 2.0 * U);
	}
	static double FindDeltaAngleRadians(double From, double To)
	{
		return UnwindRadians(To - From);
	}
};

// --- Vectors --------------------------------------------------------------------

struct FVector;

struct FVector2D
{
	double X = 0.0;
	double Y = 0.0;

	static const FVector2D ZeroVector;
	static const FVector2D UnitVector;

	constexpr FVector2D() = default;
	constexpr FVector2D(double InX, double InY)
		: X(InX), Y(InY) {}
	explicit constexpr FVector2D(double V)
		: X(V), Y(V) {}
	explicit constexpr FVector2D(EForceInit) {}
	explicit inline FVector2D(const FVector& V);

	constexpr FVector2D	 operator+(const FVector2D& V) const { return { X + V.X, Y + V.Y }; }
	constexpr FVector2D	 operator-(const FVector2D& V) const { return { X - V.X, Y - V.Y }; }
	constexpr FVector2D	 operator*(const FVector2D& V) const { return { X * V.X, Y * V.Y }; }
	constexpr FVector2D	 operator*(double S) const { return { X * S, Y * S }; }
	constexpr FVector2D	 operator/(double S) const { return { X / S, Y / S }; }
	constexpr FVector2D	 operator+(double S) const { return { X + S, Y + S }; }
	constexpr FVector2D	 operator-(double S) const { return { X - S, Y - S }; }
	constexpr FVector2D	 operator-() const { return { -X, -Y }; }
	constexpr FVector2D& operator+=(const FVector2D& V) { return *this = *this + V; }
	constexpr FVector2D& operator-=(const FVector2D& V) { return *this = *this - V; }
	constexpr FVector2D& operator*=(double S) { return *this = *this * S; }
	constexpr FVector2D& operator/=(double S) { return *this = *this / S; }
	constexpr bool		 operator==(const FVector2D& V) const { return X == V.X && Y == V.Y; }
	constexpr bool		 operator!=(const FVector2D& V) const { return !(*this == V); }
	constexpr double	 operator|(const FVector2D& V) const { return X * V.X + Y * V.Y; }
	constexpr double	 operator^(const FVector2D& V) const { return X * V.Y - Y * V.X; }
	double&				 operator[](int32 i) { return i == 0 ? X : Y; }
	double				 operator[](int32 i) const { return i == 0 ? X : Y; }

	static constexpr double DotProduct(const FVector2D& A, const FVector2D& B) { return A | B; }
	static constexpr double CrossProduct(const FVector2D& A, const FVector2D& B) { return A ^ B; }
	static double			Distance(const FVector2D& A, const FVector2D& B) { return (A - B).Size(); }

	constexpr double SizeSquared() const { return X * X + Y * Y; }
	double			 Size() const { return std::sqrt(X * X + Y * Y); }
	double			 Length() const { return Size(); }
	double			 GetAbsMax() const { return FMath::Max(std::fabs(X), std::fabs(Y)); }
	bool			 IsZero() const { return X == 0.0 && Y == 0.0; }
	bool			 IsNearlyZero(double T = 1e-4) const { return std::fabs(X) <= T && std::fabs(Y) <= T; }
	bool			 Equals(const FVector2D& V, double T = 1e-4) const { return std::fabs(X - V.X) <= T && std::fabs(Y - V.Y) <= T; }
	bool			 ContainsNaN() const { return !std::isfinite(X) || !std::isfinite(Y); }
	FVector2D		 GetSafeNormal(double Tolerance = 1e-8) const
	{
		const double Sq = SizeSquared();
		return Sq > Tolerance ? *this * (1.0 / std::sqrt(Sq)) : FVector2D();
	}
	bool Normalize(double Tolerance = 1e-8)
	{
		const double Sq = SizeSquared();
		*this = GetSafeNormal(Tolerance);
		return Sq > Tolerance;
	}
};
inline constexpr FVector2D operator*(double S, const FVector2D& V)
{
	return V * S;
}
inline const FVector2D FVector2D::ZeroVector{ 0.0, 0.0 };
inline const FVector2D FVector2D::UnitVector{ 1.0, 1.0 };

struct FVector
{
	double X = 0.0;
	double Y = 0.0;
	double Z = 0.0;

	static const FVector ZeroVector;
	static const FVector UpVector;
	static const FVector ForwardVector;
	static const FVector RightVector;

	constexpr FVector() = default;
	constexpr FVector(double InX, double InY, double InZ)
		: X(InX), Y(InY), Z(InZ) {}
	explicit constexpr FVector(double V)
		: X(V), Y(V), Z(V) {}
	explicit constexpr FVector(EForceInit) {}
	constexpr FVector(const FVector2D& V, double InZ)
		: X(V.X), Y(V.Y), Z(InZ) {}

	constexpr FVector  operator+(const FVector& V) const { return { X + V.X, Y + V.Y, Z + V.Z }; }
	constexpr FVector  operator-(const FVector& V) const { return { X - V.X, Y - V.Y, Z - V.Z }; }
	constexpr FVector  operator*(const FVector& V) const { return { X * V.X, Y * V.Y, Z * V.Z }; }
	constexpr FVector  operator*(double S) const { return { X * S, Y * S, Z * S }; }
	constexpr FVector  operator/(double S) const { return { X / S, Y / S, Z / S }; }
	constexpr FVector  operator-() const { return { -X, -Y, -Z }; }
	constexpr FVector& operator+=(const FVector& V) { return *this = *this + V; }
	constexpr FVector& operator-=(const FVector& V) { return *this = *this - V; }
	constexpr FVector& operator*=(double S) { return *this = *this * S; }
	constexpr FVector& operator/=(double S) { return *this = *this / S; }
	constexpr bool	   operator==(const FVector& V) const { return X == V.X && Y == V.Y && Z == V.Z; }
	constexpr bool	   operator!=(const FVector& V) const { return !(*this == V); }
	constexpr double   operator|(const FVector& V) const { return X * V.X + Y * V.Y + Z * V.Z; }
	constexpr FVector  operator^(const FVector& V) const { return { Y * V.Z - Z * V.Y, Z * V.X - X * V.Z, X * V.Y - Y * V.X }; }
	double&			   operator[](int32 i) { return i == 0 ? X : (i == 1 ? Y : Z); }
	double			   operator[](int32 i) const { return i == 0 ? X : (i == 1 ? Y : Z); }

	static constexpr double	 DotProduct(const FVector& A, const FVector& B) { return A | B; }
	static constexpr FVector CrossProduct(const FVector& A, const FVector& B) { return A ^ B; }
	static double			 Distance(const FVector& A, const FVector& B) { return (A - B).Size(); }
	static double			 Dist(const FVector& A, const FVector& B) { return (A - B).Size(); }
	static double			 Dist2D(const FVector& A, const FVector& B) { return (A - B).Size2D(); }
	static double			 DistSquared(const FVector& A, const FVector& B) { return (A - B).SizeSquared(); }
	static FVector			 VectorPlaneProject(const FVector& V, const FVector& N) { return V - N * (V | N); }

	constexpr double SizeSquared() const { return X * X + Y * Y + Z * Z; }
	double			 Size() const { return std::sqrt(SizeSquared()); }
	double			 Length() const { return Size(); }
	double			 Size2D() const { return std::sqrt(X * X + Y * Y); }
	bool			 IsZero() const { return X == 0.0 && Y == 0.0 && Z == 0.0; }
	bool			 IsNearlyZero(double T = 1e-4) const { return std::fabs(X) <= T && std::fabs(Y) <= T && std::fabs(Z) <= T; }
	bool			 Equals(const FVector& V, double T = 1e-4) const { return (*this - V).IsNearlyZero(T); }
	bool			 ContainsNaN() const { return !std::isfinite(X) || !std::isfinite(Y) || !std::isfinite(Z); }
	FVector			 GetSafeNormal(double Tolerance = 1e-8) const
	{
		const double Sq = SizeSquared();
		return Sq == 1.0 ? *this : (Sq < Tolerance ? FVector() : *this * (1.0 / std::sqrt(Sq)));
	}
	bool Normalize(double Tolerance = 1e-8)
	{
		const double Sq = SizeSquared();
		if (Sq > Tolerance)
		{
			*this = *this * (1.0 / std::sqrt(Sq));
			return true;
		}
		return false;
	}
	/** Turned about Axis (a unit vector) by Degrees. */
	FVector RotateAngleAxis(double Degrees, const FVector& Axis) const
	{
		const double S = std::sin(Degrees * UE_DOUBLE_PI / 180.0), C = std::cos(Degrees * UE_DOUBLE_PI / 180.0);
		const double XX = Axis.X * Axis.X, YY = Axis.Y * Axis.Y, ZZ = Axis.Z * Axis.Z, XY = Axis.X * Axis.Y, YZ = Axis.Y * Axis.Z, ZX = Axis.Z * Axis.X;
		const double XS = Axis.X * S, YS = Axis.Y * S, ZS = Axis.Z * S, OMC = 1.0 - C;
		return FVector((OMC * XX + C) * X + (OMC * XY - ZS) * Y + (OMC * ZX + YS) * Z, (OMC * XY + ZS) * X + (OMC * YY + C) * Y + (OMC * YZ - XS) * Z,
			(OMC * ZX - YS) * X + (OMC * YZ + XS) * Y + (OMC * ZZ + C) * Z);
	}
	FVector		  GetSafeNormal2D(double Tolerance = 1e-8) const { return FVector(X, Y, 0.0).GetSafeNormal(Tolerance); }
	double		  SizeSquared2D() const { return X * X + Y * Y; }
	double		  GetAbsMax() const { return FMath::Max(FMath::Max(std::fabs(X), std::fabs(Y)), std::fabs(Z)); }
	class FString ToString() const;
};
inline constexpr FVector operator*(double S, const FVector& V)
{
	return V * S;
}
inline FVector2D::FVector2D(const FVector& V)
	: X(V.X), Y(V.Y) {}
struct FVector2f
{
	float X = 0.0f;
	float Y = 0.0f;
	constexpr FVector2f() = default;
	constexpr FVector2f(float InX, float InY)
		: X(InX), Y(InY) {}
	explicit FVector2f(const FVector2D& V)
		: X(static_cast<float>(V.X)), Y(static_cast<float>(V.Y)) {}
	FVector2f operator+(const FVector2f& V) const { return { X + V.X, Y + V.Y }; }
	FVector2f operator-(const FVector2f& V) const { return { X - V.X, Y - V.Y }; }
	FVector2f operator*(float S) const { return { X * S, Y * S }; }
};
struct FVector3f
{
	float X = 0.0f;
	float Y = 0.0f;
	float Z = 0.0f;
	constexpr FVector3f() = default;
	constexpr FVector3f(float InX, float InY, float InZ)
		: X(InX), Y(InY), Z(InZ) {}
	explicit FVector3f(const FVector& V)
		: X(static_cast<float>(V.X)), Y(static_cast<float>(V.Y)), Z(static_cast<float>(V.Z)) {}
};
inline const FVector FVector::ZeroVector{ 0.0, 0.0, 0.0 };
inline const FVector FVector::UpVector{ 0.0, 0.0, 1.0 };
inline const FVector FVector::ForwardVector{ 1.0, 0.0, 0.0 };
inline const FVector FVector::RightVector{ 0.0, 1.0, 0.0 };

/** A rotation; A * B turns by B first. */
struct FQuat
{
	double X = 0.0;
	double Y = 0.0;
	double Z = 0.0;
	double W = 1.0;

	static const FQuat Identity;

	constexpr FQuat() = default;
	constexpr FQuat(double InX, double InY, double InZ, double InW)
		: X(InX), Y(InY), Z(InZ), W(InW) {}
	FQuat(const FVector& Axis, double Angle)
	{
		const double S = std::sin(0.5 * Angle);
		X = S * Axis.X;
		Y = S * Axis.Y;
		Z = S * Axis.Z;
		W = std::cos(0.5 * Angle);
	}
	void Normalize(double Tolerance = 1e-8)
	{
		const double Sq = X * X + Y * Y + Z * Z + W * W;
		const double S = Sq >= Tolerance ? 1.0 / std::sqrt(Sq) : 0.0;
		*this = Sq >= Tolerance ? FQuat(X * S, Y * S, Z * S, W * S) : FQuat();
	}
	constexpr FQuat Inverse() const { return { -X, -Y, -Z, W }; }
	constexpr FQuat operator*(const FQuat& Q) const
	{
		return { W * Q.X + X * Q.W + Y * Q.Z - Z * Q.Y, W * Q.Y - X * Q.Z + Y * Q.W + Z * Q.X, W * Q.Z + X * Q.Y - Y * Q.X + Z * Q.W,
			W * Q.W - X * Q.X - Y * Q.Y - Z * Q.Z };
	}
	constexpr FVector RotateVector(const FVector& V) const
	{
		const FVector Q(X, Y, Z);
		const FVector T = (Q ^ V) * 2.0;
		return V + T * W + (Q ^ T);
	}
	constexpr FVector UnrotateVector(const FVector& V) const { return Inverse().RotateVector(V); }
	constexpr FVector operator*(const FVector& V) const { return RotateVector(V); }
	FVector			  GetForwardVector() const { return RotateVector(FVector(1.0, 0.0, 0.0)); }
	FVector			  GetRightVector() const { return RotateVector(FVector(0.0, 1.0, 0.0)); }
	FVector			  GetUpVector() const { return RotateVector(FVector(0.0, 0.0, 1.0)); }
	FVector			  GetAxisX() const { return GetForwardVector(); }
	FVector			  GetAxisY() const { return GetRightVector(); }
	FVector			  GetAxisZ() const { return GetUpVector(); }
	FQuat			  GetNormalized() const
	{
		FQuat Q(*this);
		Q.Normalize();
		return Q;
	}
	struct FRotator Rotator() const; // Math/Transform.h
};
inline const FQuat FQuat::Identity{ 0.0, 0.0, 0.0, 1.0 };

struct FIntPoint
{
	int32 X = 0;
	int32 Y = 0;
	constexpr FIntPoint() = default;
	constexpr FIntPoint(int32 InX, int32 InY)
		: X(InX), Y(InY) {}
	constexpr bool operator==(const FIntPoint& P) const { return X == P.X && Y == P.Y; }
	constexpr bool operator!=(const FIntPoint& P) const { return !(*this == P); }
};

// --- Containers -----------------------------------------------------------------

struct FDefaultAllocator
{
	static constexpr int32 Inline = 0;
};
template <int32 N>
struct TInlineAllocator
{
	static constexpr int32 Inline = N;
};
template <int32 N>
struct TFixedAllocator
{
	static constexpr int32 Inline = N;
};

template <typename T>
class TArrayView;
template <typename T>
struct TObjectPtr;
template <typename T>
struct TShimPointer : std::is_pointer<T>
{
};
template <typename T>
struct TShimPointer<TObjectPtr<T>> : std::true_type
{
};

/** Where a loop over an array is: like Unreal's own, no pointer, so that an array is not taken for one of the standard
 *  library's ranges here (as a std::span, say) where Unreal's would not be. */
template <typename T>
class TShimIterator
{
public:
	using iterator_category = std::random_access_iterator_tag;
	using value_type = std::remove_const_t<T>;
	using difference_type = std::ptrdiff_t;
	using pointer = T*;
	using reference = T&;

	TShimIterator() = default;
	explicit TShimIterator(T* InAt)
		: At(InAt) {}
	T&			   operator*() const { return *At; }
	T*			   operator->() const { return At; }
	T&			   operator[](std::ptrdiff_t N) const { return At[N]; }
	TShimIterator& operator++()
	{
		++At;
		return *this;
	}
	TShimIterator& operator--()
	{
		--At;
		return *this;
	}
	TShimIterator  operator++(int) { return TShimIterator(At++); }
	TShimIterator  operator--(int) { return TShimIterator(At--); }
	TShimIterator& operator+=(std::ptrdiff_t N)
	{
		At += N;
		return *this;
	}
	TShimIterator& operator-=(std::ptrdiff_t N)
	{
		At -= N;
		return *this;
	}
	TShimIterator		 operator+(std::ptrdiff_t N) const { return TShimIterator(At + N); }
	TShimIterator		 operator-(std::ptrdiff_t N) const { return TShimIterator(At - N); }
	friend TShimIterator operator+(std::ptrdiff_t N, TShimIterator I) { return I + N; }
	std::ptrdiff_t		 operator-(TShimIterator O) const { return At - O.At; }
	auto				 operator<=>(const TShimIterator&) const = default;

private:
	T* At = nullptr;
};

/** An array; the first few of a TInlineAllocator's are in it. */
template <typename T, typename Allocator = FDefaultAllocator>
class TArray
{
	static constexpr int32 Inline = Allocator::Inline;

public:
	using ElementType = T;

	TArray() {}
	TArray(std::initializer_list<T> L) { CopyFrom(L.begin(), static_cast<int32>(L.size())); }
	TArray(const T* P, int32 N) { CopyFrom(P, N); }
	TArray(const TArray& O) { CopyFrom(O.Data, O.Count); }
	TArray(TArray&& O) noexcept { Take(O); }
	template <typename A>
	TArray(const TArray<T, A>& O)
	{
		CopyFrom(O.GetData(), O.Num());
	}
	template <typename U>
	explicit TArray(const TArrayView<U>& V)
	{
		CopyFrom(V.GetData(), V.Num());
	}
	~TArray() { Free(); }

	TArray& operator=(const TArray& O)
	{
		if (this != &O)
		{
			Reset();
			CopyFrom(O.Data, O.Count);
		}
		return *this;
	}
	TArray& operator=(TArray&& O) noexcept
	{
		if (this != &O)
		{
			Free();
			Take(O);
		}
		return *this;
	}
	template <typename A>
	TArray& operator=(const TArray<T, A>& O)
	{
		Reset();
		CopyFrom(O.GetData(), O.Num());
		return *this;
	}
	template <typename U>
	TArray& operator=(const TArrayView<U>& V)
	{
		TArray Copy(V);
		return *this = MoveTemp(Copy);
	}
	TArray& operator=(std::initializer_list<T> L)
	{
		Reset();
		CopyFrom(L.begin(), static_cast<int32>(L.size()));
		return *this;
	}

	int32	 Num() const { return Count; }
	int32	 Max() const { return Room; }
	bool	 IsEmpty() const { return Count == 0; }
	bool	 IsValidIndex(int32 i) const { return i >= 0 && i < Count; }
	T*		 GetData() { return Data; }
	const T* GetData() const { return Data; }
	T&		 operator[](int32 i)
	{
		SHIM_CHECK(IsValidIndex(i));
		return Data[i];
	}
	const T& operator[](int32 i) const
	{
		SHIM_CHECK(IsValidIndex(i));
		return Data[i];
	}
	T&		 Last(int32 Back = 0) { return (*this)[Count - 1 - Back]; }
	const T& Last(int32 Back = 0) const { return (*this)[Count - 1 - Back]; }
	TShimIterator<T>	   begin() { return TShimIterator<T>(Data); }
	TShimIterator<T>	   end() { return TShimIterator<T>(Data + Count); }
	TShimIterator<const T> begin() const { return TShimIterator<const T>(Data); }
	TShimIterator<const T> end() const { return TShimIterator<const T>(Data + Count); }

	void Reserve(int32 N)
	{
		if (N > Room)
		{
			Grow(N);
		}
	}
	int32 Add(const T& V)
	{
		if (Count == Room)
		{
			T Copy(V); // V may be in this array
			Grow(Count + 1);
			new (Data + Count) T(MoveTemp(Copy));
		}
		else
		{
			new (Data + Count) T(V);
		}
		return Count++;
	}
	int32 Add(T&& V)
	{
		if (Count == Room)
		{
			T Taken(MoveTemp(V));
			Grow(Count + 1);
			new (Data + Count) T(MoveTemp(Taken));
		}
		else
		{
			new (Data + Count) T(MoveTemp(V));
		}
		return Count++;
	}
	template <typename... Args>
	int32 Emplace(Args&&... A)
	{
		return Add(T(static_cast<Args&&>(A)...));
	}
	template <typename... Args>
	T& Emplace_GetRef(Args&&... A)
	{
		Emplace(static_cast<Args&&>(A)...);
		return Last();
	}
	T& Add_GetRef(const T& V)
	{
		Add(V);
		return Last();
	}
	T& Add_GetRef(T&& V)
	{
		Add(MoveTemp(V));
		return Last();
	}
	int32 AddDefaulted(int32 N = 1)
	{
		const int32 At = Count;
		SetNum(Count + N);
		return At;
	}
	int32 AddZeroed(int32 N = 1) { return AddDefaulted(N); }
	T&	  AddDefaulted_GetRef()
	{
		AddDefaulted();
		return Last();
	}
	int32 AddUnique(const T& V)
	{
		const int32 At = Find(V);
		return At != INDEX_NONE ? At : Add(V);
	}
	void Init(const T& V, int32 N)
	{
		const T Copy(V);
		Reset();
		Reserve(N);
		for (; Count < N; ++Count)
		{
			new (Data + Count) T(Copy);
		}
	}
	void SetNum(int32 N)
	{
		Reserve(N);
		for (; Count < N; ++Count)
		{
			new (Data + Count) T();
		}
		Cut(N);
	}
	void SetNumZeroed(int32 N) { SetNum(N); }
	void SetNumUninitialized(int32 N)
	{
		Reserve(N);
		for (; Count < N; ++Count)
		{
			new (Data + Count) T;
		}
		Cut(N);
	}
	void Reset(int32 N = 0)
	{
		Cut(0);
		Reserve(N);
	}
	void Empty(int32 N = 0) { Reset(N); }
	void Insert(const T& V, int32 At)
	{
		SHIM_CHECK(At >= 0 && At <= Count);
		Add(V);
		std::rotate(Data + At, Data + Count - 1, Data + Count);
	}
	void RemoveAt(int32 At, EAllowShrinking) { RemoveAt(At); }
	void RemoveAt(int32 At, int32 N = 1, EAllowShrinking = EAllowShrinking::No)
	{
		SHIM_CHECK(At >= 0 && N >= 0 && At + N <= Count);
		std::move(Data + At + N, Data + Count, Data + At);
		Cut(Count - N);
	}
	void RemoveAtSwap(int32 At)
	{
		SHIM_CHECK(IsValidIndex(At));
		if (At != Count - 1)
		{
			Data[At] = MoveTemp(Data[Count - 1]);
		}
		Cut(Count - 1);
	}
	T Pop()
	{
		T V(MoveTemp(Last()));
		Cut(Count - 1);
		return V;
	}
	template <typename Pred>
	int32 RemoveAll(Pred P)
	{
		T*			To = std::remove_if(Data, Data + Count, P);
		const int32 N = static_cast<int32>(Data + Count - To);
		Cut(Count - N);
		return N;
	}
	int32 Remove(const T& V)
	{
		const T Copy(V);
		return RemoveAll([&Copy](const T& X) { return X == Copy; });
	}
	template <typename A>
	void Append(const TArray<T, A>& O)
	{
		Append(O.GetData(), O.Num());
	}
	template <typename A>
	void Append(TArray<T, A>&& O)
	{
		Reserve(Count + O.Num());
		for (T& V : O)
		{
			Add(MoveTemp(V));
		}
		O.Reset();
	}
	template <typename U>
	void Append(const TArrayView<U>& V)
	{
		Append(V.GetData(), V.Num());
	}
	void Append(std::initializer_list<T> L) { Append(L.begin(), static_cast<int32>(L.size())); }
	void Append(const T* P, int32 N)
	{
		if (P >= Data && P < Data + Count) // some of itself
		{
			TArray Copy(P, N);
			Append(Copy.Data, N);
			return;
		}
		Reserve(Count + N);
		for (int32 i = 0; i < N; ++i, ++Count)
		{
			new (Data + Count) T(P[i]);
		}
	}
	TArray& operator+=(const TArray& O)
	{
		Append(O);
		return *this;
	}

	template <typename U>
	int32 Find(const U& V) const
	{
		for (int32 i = 0; i < Count; ++i)
		{
			if (Data[i] == V)
			{
				return i;
			}
		}
		return INDEX_NONE;
	}
	template <typename U>
	bool Contains(const U& V) const
	{
		return Find(V) != INDEX_NONE;
	}
	template <typename U>
	int32 IndexOfByKey(const U& V) const
	{
		return Find(V);
	}
	template <typename U>
	T* FindByKey(const U& V)
	{
		const int32 i = Find(V);
		return i == INDEX_NONE ? nullptr : Data + i;
	}
	template <typename Pred>
	int32 IndexOfByPredicate(Pred P) const
	{
		for (int32 i = 0; i < Count; ++i)
		{
			if (P(Data[i]))
			{
				return i;
			}
		}
		return INDEX_NONE;
	}
	template <typename Pred>
	bool ContainsByPredicate(Pred P) const
	{
		return IndexOfByPredicate(P) != INDEX_NONE;
	}
	template <typename Pred>
	const T* FindByPredicate(Pred P) const
	{
		const int32 i = IndexOfByPredicate(P);
		return i == INDEX_NONE ? nullptr : Data + i;
	}
	template <typename Pred>
	T* FindByPredicate(Pred P)
	{
		const int32 i = IndexOfByPredicate(P);
		return i == INDEX_NONE ? nullptr : Data + i;
	}
	template <typename Pred>
	TArray FilterByPredicate(Pred P) const
	{
		TArray Out;
		for (const T& V : *this)
		{
			if (P(V))
			{
				Out.Add(V);
			}
		}
		return Out;
	}

	void StableSort() { std::stable_sort(begin(), end()); }
	void Sort()
	{
		Sort([](const T& A, const T& B) { return A < B; });
	}
	/** Unreal's Sort leaves equal elements in an order of its own. The curb code sorts a few wheels at a time, two of which are
	 *  often equal, and which of them then goes first is what the robot does: so a few are sorted here as there, the greatest
	 *  put last (of equals, the first), then the greatest of the rest. */
	template <typename Less>
	void Sort(Less L)
	{
		if (Count > 8)
		{
			StableSort(L);
			return;
		}
		auto IsLess = [&L](const T& A, const T& B) {
			if constexpr (TShimPointer<T>::value)
			{
				return L(*A, *B);
			}
			else
			{
				return L(A, B);
			}
		};
		for (int32 End = Count - 1; End > 0; --End)
		{
			int32 Greatest = 0;
			for (int32 i = 1; i <= End; ++i)
			{
				Greatest = IsLess(Data[Greatest], Data[i]) ? i : Greatest;
			}
			std::swap(Data[Greatest], Data[End]);
		}
	}
	/** An array of pointers is sorted by what they point at, as Unreal does. */
	template <typename Less>
	void StableSort(Less L)
	{
		if constexpr (TShimPointer<T>::value)
		{
			std::stable_sort(begin(), end(), [&L](const T& A, const T& B) { return L(*A, *B); });
		}
		else
		{
			std::stable_sort(begin(), end(), L);
		}
	}

	template <typename A>
	bool operator==(const TArray<T, A>& O) const
	{
		return Count == O.Num() && std::equal(begin(), end(), O.begin());
	}
	template <typename A>
	bool operator!=(const TArray<T, A>& O) const
	{
		return !(*this == O);
	}

private:
	T* Local() { return reinterpret_cast<T*>(Raw); }

	void CopyFrom(const T* P, int32 N)
	{
		Reserve(N);
		if constexpr (std::is_trivially_copyable_v<T>)
		{
			if (N > 0)
			{
				std::memcpy(static_cast<void*>(Data), P, N * sizeof(T));
			}
			Count = N;
		}
		else
		{
			for (; Count < N; ++Count)
			{
				new (Data + Count) T(P[Count]);
			}
		}
	}
	void Cut(int32 N)
	{
		if constexpr (std::is_trivially_destructible_v<T>)
		{
			Count = N < Count ? N : Count;
		}
		else
		{
			while (Count > N)
			{
				Data[--Count].~T();
			}
		}
	}
	void Grow(int32 AtLeast)
	{
		int32 N = Room + (Room >> 1) + 4;
		N = N < AtLeast ? AtLeast : N;
		T* To = static_cast<T*>(::operator new(static_cast<std::size_t>(N) * sizeof(T), std::align_val_t(alignof(T))));
		if constexpr (std::is_trivially_copyable_v<T>)
		{
			if (Count > 0)
			{
				std::memcpy(static_cast<void*>(To), Data, Count * sizeof(T));
			}
		}
		else
		{
			for (int32 i = 0; i < Count; ++i)
			{
				new (To + i) T(MoveTemp(Data[i]));
				Data[i].~T();
			}
		}
		Release();
		Data = To;
		Room = N;
	}
	void Release()
	{
		if (Data != Local())
		{
			::operator delete(static_cast<void*>(Data), std::align_val_t(alignof(T)));
		}
	}
	void Free()
	{
		Cut(0);
		Release();
		Data = Local();
		Room = Inline;
	}
	void Take(TArray& O)
	{
		Data = Local();
		Room = Inline;
		Count = 0;
		if (O.Data != O.Local())
		{
			Data = O.Data;
			Room = O.Room;
			Count = O.Count;
			O.Data = O.Local();
			O.Room = Inline;
			O.Count = 0;
		}
		else
		{
			for (; Count < O.Count; ++Count)
			{
				new (Data + Count) T(MoveTemp(O.Data[Count]));
			}
			O.Cut(0);
		}
	}

	alignas(T) unsigned char Raw[Inline > 0 ? Inline * sizeof(T) : 1];
	T*	  Data = Local();
	int32 Count = 0;
	int32 Room = Inline;
};

/** Some elements of an array that is somebody else's. */
template <typename T>
class TArrayView
{
	using Bare = std::remove_const_t<T>;

public:
	TArrayView() = default;
	TArrayView(T* P, int32 N)
		: Data(P), Count(N) {}
	template <typename A>
	TArrayView(TArray<Bare, A>& O)
		: Data(O.GetData()), Count(O.Num()) {}
	template <typename A, typename U = T, typename = std::enable_if_t<std::is_const_v<U>>>
	TArrayView(const TArray<Bare, A>& O)
		: Data(O.GetData()), Count(O.Num()) {}
	template <std::size_t N>
	TArrayView(T (&A)[N])
		: Data(A), Count(static_cast<int32>(N)) {}
	template <typename U = T, typename = std::enable_if_t<std::is_const_v<U>>>
	TArrayView(std::initializer_list<Bare> L)
		: Data(L.begin()), Count(static_cast<int32>(L.size())) {}
	template <typename U = T, typename = std::enable_if_t<std::is_const_v<U>>>
	TArrayView(const TArrayView<Bare>& V)
		: Data(V.GetData()), Count(V.Num()) {}

	int32 Num() const { return Count; }
	bool  IsEmpty() const { return Count == 0; }
	bool  IsValidIndex(int32 i) const { return i >= 0 && i < Count; }
	T*	  GetData() const { return Data; }
	T&	  operator[](int32 i) const
	{
		SHIM_CHECK(IsValidIndex(i));
		return Data[i];
	}
	T&		   Last(int32 Back = 0) const { return (*this)[Count - 1 - Back]; }
	TShimIterator<T> begin() const { return TShimIterator<T>(Data); }
	TShimIterator<T> end() const { return TShimIterator<T>(Data + Count); }
	TArrayView Slice(int32 At, int32 N) const
	{
		SHIM_CHECK(At >= 0 && N >= 0 && At + N <= Count);
		return TArrayView(Data + At, N);
	}
	TArrayView Left(int32 N) const { return TArrayView(Data, FMath::Min(N, Count)); }
	template <typename U>
	bool Contains(const U& V) const
	{
		return std::find(begin(), end(), V) != end();
	}
	template <typename Pred>
	bool ContainsByPredicate(Pred P) const
	{
		return std::find_if(begin(), end(), P) != end();
	}

private:
	T*	  Data = nullptr;
	int32 Count = 0;
};
template <typename T>
using TConstArrayView = TArrayView<const T>;

template <typename T, std::size_t N>
TArrayView<T> MakeArrayView(T (&A)[N])
{
	return TArrayView<T>(A);
}
template <typename T>
TArrayView<T> MakeArrayView(T* P, int32 N)
{
	return TArrayView<T>(P, N);
}
template <typename T, typename A>
TArrayView<T> MakeArrayView(TArray<T, A>& O)
{
	return TArrayView<T>(O);
}
template <typename T, typename A>
TArrayView<const T> MakeArrayView(const TArray<T, A>& O)
{
	return TArrayView<const T>(O);
}

template <typename K, typename V>
struct TPair
{
	K Key{};
	V Value{};
	TPair() = default;
	TPair(const K& InKey, const V& InValue)
		: Key(InKey), Value(InValue) {}
	bool operator==(const TPair& O) const { return Key == O.Key && Value == O.Value; }
};

class FString;
template <typename K>
struct TShimHash
{
	std::size_t operator()(const K& Key) const { return std::hash<K>()(Key); }
};
template <typename E>
struct TShimIntHash
{
	std::size_t operator()(E Key) const
	{
		uint64 H = static_cast<uint64>(Key) * 0x9E3779B97F4A7C15ull;
		return static_cast<std::size_t>(H ^ (H >> 32));
	}
};
template <>
struct TShimHash<uint64> : TShimIntHash<uint64>
{
};

/** A map; walked in the order its keys were first added (what Unreal's does while none is taken out). */
template <typename K, typename V>
class TMap
{
public:
	using FPair = TPair<K, V>;
	TMap() = default;
	TMap(std::initializer_list<FPair> L)
	{
		for (const FPair& P : L)
		{
			Add(P.Key, P.Value);
		}
	}
	V& Add(const K& Key, const V& Value)
	{
		V& Slot = SlotOf(Key);
		Slot = Value;
		return Slot;
	}
	V& Add(const K& Key, V&& Value)
	{
		V& Slot = SlotOf(Key);
		Slot = static_cast<V&&>(Value);
		return Slot;
	}
	V& Add(const K& Key)
	{
		V& Slot = SlotOf(Key);
		Slot = V();
		return Slot;
	}
	template <typename... Args>
	V& Emplace(const K& Key, Args&&... A)
	{
		V& Slot = SlotOf(Key);
		Slot = V(static_cast<Args&&>(A)...);
		return Slot;
	}
	V* Find(const K& Key)
	{
		auto It = At.find(Key);
		return It == At.end() ? nullptr : &Pairs[It->second].Value;
	}
	const V* Find(const K& Key) const { return const_cast<TMap*>(this)->Find(Key); }
	V&		 FindChecked(const K& Key)
	{
		V* There = Find(Key);
		SHIM_CHECK(There);
		return *There;
	}
	const V& FindChecked(const K& Key) const
	{
		const V* There = Find(Key);
		SHIM_CHECK(There);
		return *There;
	}
	V& FindOrAdd(const K& Key) { return SlotOf(Key); }
	V& FindOrAdd(const K& Key, const V& Else)
	{
		V* Found = Find(Key);
		return Found ? *Found : Add(Key, Else);
	}
	V FindRef(const K& Key) const
	{
		const V* Found = Find(Key);
		return Found ? *Found : V();
	}
	V FindRef(const K& Key, V Else) const
	{
		const V* Found = Find(Key);
		return Found ? *Found : Else;
	}
	V&		 operator[](const K& Key) { return FindChecked(Key); }
	const V& operator[](const K& Key) const { return FindChecked(Key); }
	bool	 Contains(const K& Key) const { return At.count(Key) != 0; }
	int32	 Num() const { return static_cast<int32>(Pairs.size()); }
	bool	 IsEmpty() const { return Pairs.empty(); }
	int32	 Remove(const K& Key)
	{
		auto It = At.find(Key);
		if (It == At.end())
		{
			return 0;
		}
		Drop(It->second);
		return 1;
	}
	bool RemoveAndCopyValue(const K& Key, V& Out)
	{
		V* Found = Find(Key);
		if (!Found)
		{
			return false;
		}
		Out = MoveTemp(*Found);
		Remove(Key);
		return true;
	}
	void Reset()
	{
		At.clear();
		Pairs.clear();
	}
	void Empty(int32 = 0) { Reset(); }
	void Reserve(int32 N)
	{
		At.reserve(N);
		Pairs.reserve(N);
	}
	void Append(const TMap& O)
	{
		for (const FPair& P : O.Pairs)
		{
			Add(P.Key, P.Value);
		}
	}
	template <typename A>
	int32 GetKeys(A& Out) const
	{
		Out.Reset();
		for (const FPair& P : Pairs)
		{
			Out.Add(P.Key);
		}
		return Num();
	}
	template <typename A>
	void GenerateKeyArray(A& Out) const
	{
		GetKeys(Out);
	}
	template <typename A>
	void GenerateValueArray(A& Out) const
	{
		Out.Reset();
		for (const FPair& P : Pairs)
		{
			Out.Add(P.Value);
		}
	}
	template <typename F>
	void KeySort(F&& Less)
	{
		std::stable_sort(Pairs.begin(), Pairs.end(), [&](const FPair& A, const FPair& B) { return Less(A.Key, B.Key); });
		Index();
	}
	auto begin() { return Pairs.begin(); }
	auto end() { return Pairs.end(); }
	auto begin() const { return Pairs.begin(); }
	auto end() const { return Pairs.end(); }

	template <typename M, typename P>
	class TIteratorOf
	{
	public:
		explicit TIteratorOf(M& InMap)
			: Map(InMap) {}
		explicit	 operator bool() const { return i < Map.Num(); }
		TIteratorOf& operator++()
		{
			++i;
			return *this;
		}
		const K& Key() const { return Map.Pairs[i].Key; }
		auto&	 Value() const { return Map.Pairs[i].Value; }
		P&		 operator*() const { return Map.Pairs[i]; }
		P*		 operator->() const { return &Map.Pairs[i]; }
		void	 RemoveCurrent()
		{
			Map.Drop(i);
			--i;
		}

	private:
		M&	  Map;
		int32 i = 0;
	};
	using TIterator = TIteratorOf<TMap, FPair>;
	using TConstIterator = TIteratorOf<const TMap, const FPair>;
	TIterator	   CreateIterator() { return TIterator(*this); }
	TConstIterator CreateConstIterator() const { return TConstIterator(*this); }

private:
	V& SlotOf(const K& Key)
	{
		auto [It, bNew] = At.try_emplace(Key, static_cast<int32>(Pairs.size()));
		if (bNew)
		{
			Pairs.emplace_back(Key, V());
		}
		return Pairs[It->second].Value;
	}
	void Drop(int32 i)
	{
		Pairs.erase(Pairs.begin() + i);
		Index();
	}
	void Index()
	{
		At.clear();
		for (int32 i = 0; i < Num(); ++i)
		{
			At[Pairs[i].Key] = i;
		}
	}
	std::unordered_map<K, int32, TShimHash<K>> At;
	std::vector<FPair>						   Pairs;
};
/** A set, walked likewise. */
template <typename K>
class TSet
{
public:
	TSet() = default;
	TSet(std::initializer_list<K> L)
	{
		for (const K& X : L)
		{
			Add(X);
		}
	}
	template <typename A>
	explicit TSet(const TArray<K, A>& L)
	{
		for (const K& X : L)
		{
			Add(X);
		}
	}
	void Add(const K& Key, bool* bWas = nullptr)
	{
		const bool bIn = Map.Contains(Key);
		if (bWas)
		{
			*bWas = bIn;
		}
		Map.FindOrAdd(Key);
	}
	template <typename A>
	void Append(const A& L)
	{
		for (const K& X : L)
		{
			Add(X);
		}
	}
	int32	 Remove(const K& Key) { return Map.Remove(Key); }
	bool	 Contains(const K& Key) const { return Map.Contains(Key); }
	const K* Find(const K& Key) const
	{
		const auto It = Map.At.find(Key);
		return It == Map.At.end() ? nullptr : &Map.Pairs[It->second].Key;
	}
	int32	  Num() const { return Map.Num(); }
	bool	  IsEmpty() const { return Map.IsEmpty(); }
	void	  Reset() { Map.Reset(); }
	void	  Empty(int32 = 0) { Map.Reset(); }
	void	  Reserve(int32 N) { Map.Reserve(N); }
	TArray<K> Array() const
	{
		TArray<K> Out;
		Map.GetKeys(Out);
		return Out;
	}
	class TIt
	{
	public:
		typename std::vector<TPair<K, char>>::const_iterator It;
		const K&											 operator*() const { return It->Key; }
		TIt&												 operator++()
		{
			++It;
			return *this;
		}
		bool operator!=(const TIt& O) const { return It != O.It; }
	};
	class TIterator
	{
	public:
		explicit TIterator(TMap<K, char>& M)
			: It(M.CreateIterator()) {}
		explicit   operator bool() const { return static_cast<bool>(It); }
		TIterator& operator++()
		{
			++It;
			return *this;
		}
		const K& operator*() const { return It.Key(); }
		const K* operator->() const { return &It.Key(); }
		void	 RemoveCurrent() { It.RemoveCurrent(); }

	private:
		typename TMap<K, char>::TIterator It;
	};
	TIterator CreateIterator() { return TIterator(Map); }
	TIt		  begin() const { return TIt{ Map.begin() }; }
	TIt		  end() const { return TIt{ Map.end() }; }

private:
	TMap<K, char> Map;
};

template <typename A = FDefaultAllocator>
class TBitArray
{
public:
	void		   Init(bool bValue, int32 N) { Bits.assign(N, bValue ? 1 : 0); }
	int32		   Num() const { return static_cast<int32>(Bits.size()); }
	bool		   IsValidIndex(int32 i) const { return i >= 0 && i < Num(); }
	unsigned char& operator[](int32 i)
	{
		SHIM_CHECK(IsValidIndex(i));
		return Bits[i];
	}
	bool operator[](int32 i) const
	{
		SHIM_CHECK(IsValidIndex(i));
		return Bits[i] != 0;
	}
	void  Reset() { Bits.clear(); }
	void  Empty() { Bits.clear(); }
	int32 CountSetBits() const { return static_cast<int32>(std::count(Bits.begin(), Bits.end(), 1)); }

private:
	std::vector<unsigned char> Bits;
};
/** The indices of the bits that are set, in order. */
template <typename A = FDefaultAllocator>
class TConstSetBitIterator
{
public:
	explicit TConstSetBitIterator(const TBitArray<A>& InBits)
		: Bits(InBits)
	{
		Skip();
	}
	explicit operator bool() const { return At < Bits.Num(); }
	void	 operator++()
	{
		++At;
		Skip();
	}
	int32 GetIndex() const { return At; }

private:
	void Skip()
	{
		while (At < Bits.Num() && !Bits[At])
		{
			++At;
		}
	}
	const TBitArray<A>& Bits;
	int32				At = 0;
};

template <typename T>
class TOptional
{
public:
	TOptional() = default;
	TOptional(const T& V)
		: Value(V) {}
	TOptional(T&& V)
		: Value(MoveTemp(V)) {}
	bool	 IsSet() const { return Value.has_value(); }
	explicit operator bool() const { return IsSet(); }
	T&		 GetValue()
	{
		SHIM_CHECK(IsSet());
		return *Value;
	}
	const T& GetValue() const
	{
		SHIM_CHECK(IsSet());
		return *Value;
	}
	T		 Get(const T& Default) const { return Value ? *Value : Default; }
	T&		 operator*() { return GetValue(); }
	const T& operator*() const { return GetValue(); }
	T*		 operator->() { return &GetValue(); }
	const T* operator->() const { return &GetValue(); }
	void	 Reset() { Value.reset(); }
	template <typename... Args>
	T& Emplace(Args&&... A)
	{
		return Value.emplace(static_cast<Args&&>(A)...);
	}

private:
	std::optional<T> Value;
};

template <typename T>
class TUniquePtr
{
public:
	TUniquePtr() = default;
	TUniquePtr(std::nullptr_t) {}
	explicit TUniquePtr(T* P)
		: Ptr(P) {}
	TUniquePtr(TUniquePtr&&) = default;
	template <typename U, typename = std::enable_if_t<std::is_convertible_v<U*, T*>>>
	TUniquePtr(TUniquePtr<U>&& O)
		: Ptr(O.Release())
	{
	}
	T*			Release() { return Ptr.release(); }
	TUniquePtr& operator=(TUniquePtr&&) = default;
	TUniquePtr& operator=(std::nullptr_t)
	{
		Ptr.reset();
		return *this;
	}
	bool	 IsValid() const { return Ptr != nullptr; }
	explicit operator bool() const { return IsValid(); }
	T*		 Get() const { return Ptr.get(); }
	T&		 operator*() const { return *Ptr; }
	T*		 operator->() const { return Ptr.get(); }
	void	 Reset(T* P = nullptr) { Ptr.reset(P); }

private:
	std::unique_ptr<T> Ptr;
};
template <typename T, typename... Args>
TUniquePtr<T> MakeUnique(Args&&... A)
{
	return TUniquePtr<T>(new T(static_cast<Args&&>(A)...));
}

enum class ESPMode
{
	NotThreadSafe,
	ThreadSafe
};
template <typename T, ESPMode Mode = ESPMode::ThreadSafe>
class TSharedPtr
{
public:
	TSharedPtr() = default;
	TSharedPtr(std::shared_ptr<T> P)
		: Ptr(MoveTemp(P)) {}
	TSharedPtr(std::nullptr_t) {}
	template <typename U, typename = std::enable_if_t<std::is_convertible_v<U*, T*>>>
	TSharedPtr(const TSharedPtr<U, Mode>& P)
		: Ptr(P.Std())
	{
	}
	bool					  IsValid() const { return Ptr != nullptr; }
	explicit				  operator bool() const { return IsValid(); }
	T*						  Get() const { return Ptr.get(); }
	T&						  operator*() const { return *Ptr; }
	T*						  operator->() const { return Ptr.get(); }
	void					  Reset() { Ptr.reset(); }
	TSharedPtr				  ToSharedRef() const { return *this; }
	const std::shared_ptr<T>& Std() const { return Ptr; }

private:
	std::shared_ptr<T> Ptr;
};
template <typename T, ESPMode Mode = ESPMode::ThreadSafe>
class TWeakPtr
{
public:
	TWeakPtr() = default;
	TWeakPtr(const TSharedPtr<T, Mode>& P)
		: Ptr(P.Std()) {}
	TSharedPtr<T, Mode> Pin() const { return TSharedPtr<T, Mode>(Ptr.lock()); }
	bool				IsValid() const { return !Ptr.expired(); }
	void				Reset() { Ptr.reset(); }

private:
	std::weak_ptr<T> Ptr;
};
template <typename T, ESPMode Mode = ESPMode::ThreadSafe>
using TSharedRef = TSharedPtr<T, Mode>;
template <typename T, ESPMode Mode = ESPMode::ThreadSafe, typename... Args>
TSharedPtr<T, Mode> MakeShared(Args&&... A)
{
	return TSharedPtr<T, Mode>(std::make_shared<T>(static_cast<Args&&>(A)...));
}

template <typename Sig>
class TFunctionRef;
/** A callable of somebody else's, for as long as the call it is passed to. */
template <typename R, typename... Args>
class TFunctionRef<R(Args...)>
{
public:
	template <typename F, typename = std::enable_if_t<!std::is_same_v<std::decay_t<F>, TFunctionRef>>>
	TFunctionRef(F&& Fn)
		: Obj(const_cast<void*>(static_cast<const void*>(std::addressof(Fn)))), Call([](void* P, Args... A) -> R {
			return (*static_cast<std::add_pointer_t<std::remove_reference_t<F>>>(P))(static_cast<Args&&>(A)...);
		})
	{
	}
	R operator()(Args... A) const { return Call(Obj, static_cast<Args&&>(A)...); }

private:
	void* Obj;
	R(*Call)
	(void*, Args...);
};
template <typename Sig>
class TFunction : public std::function<Sig>
{
public:
	using std::function<Sig>::function;
	bool IsSet() const { return static_cast<bool>(*this); }
};

// --- Text -----------------------------------------------------------------------

inline int ShimCompareNoCase(const char* A, const char* B)
{
	for (;; ++A, ++B)
	{
		const int X = std::tolower(static_cast<unsigned char>(*A)), Y = std::tolower(static_cast<unsigned char>(*B));
		if (X != Y || X == 0)
		{
			return X - Y;
		}
	}
}

inline std::size_t ShimHashNoCase(const FString& S);
struct FCString
{
	static int32  Strcmp(const char* A, const char* B) { return std::strcmp(A, B); }
	static int32  Stricmp(const char* A, const char* B) { return ShimCompareNoCase(A, B); }
	static double Atod(const char* S) { return std::atof(S); }
	static float  Atof(const char* S) { return static_cast<float>(std::atof(S)); }
	static int32  Atoi(const char* S) { return std::atoi(S); }
};

namespace ESearchCase
{
	enum Type
	{
		CaseSensitive,
		IgnoreCase
	};
} // namespace ESearchCase

class FString
{
public:
	FString() = default;
	FString(const char* S)
		: Text(S ? S : "") {}
	explicit FString(std::string S)
		: Text(std::move(S)) {}

	template <typename... Args>
	static FString Printf(const char* Fmt, Args... A)
	{
		if constexpr (sizeof...(Args) == 0)
		{
			return FString(Unescape(Fmt));
		}
		else
		{
			char	  Short[512];
			const int N = std::snprintf(Short, sizeof(Short), Fmt, A...);
			if (N < static_cast<int>(sizeof(Short)))
			{
				return FString(Short);
			}
			std::string Long(static_cast<std::size_t>(N) + 1, '\0');
			std::snprintf(Long.data(), Long.size(), Fmt, A...);
			Long.resize(N);
			return FString(std::move(Long));
		}
	}
	template <typename A>
	static FString Join(const TArray<FString, A>& Parts, const char* Between)
	{
		FString Out;
		for (int32 i = 0; i < Parts.Num(); ++i)
		{
			Out += i ? Between : "";
			Out += Parts[i];
		}
		return Out;
	}

	const char* operator*() const { return Text.c_str(); }
	int32		Len() const { return static_cast<int32>(Text.size()); }
	bool		IsEmpty() const { return Text.empty(); }
	void		Reset(int32 = 0) { Text.clear(); }
	void		Empty(int32 = 0) { Text.clear(); }
	FString&	operator+=(const FString& S)
	{
		Text += S.Text;
		return *this;
	}
	FString& operator+=(const char* S)
	{
		Text += S;
		return *this;
	}
	FString& operator+=(char C)
	{
		Text += C;
		return *this;
	}
	void		   AppendChar(char C) { Text += C; }
	friend FString operator+(FString A, const FString& B) { return A += B; }
	friend FString operator+(FString A, const char* B) { return A += B; }
	friend FString operator+(const char* A, const FString& B) { return FString(A) += B; }
	bool		   operator==(const FString& S) const { return ShimCompareNoCase(**this, *S) == 0; }
	bool		   operator==(const char* S) const { return ShimCompareNoCase(**this, S) == 0; }
	bool		   operator!=(const FString& S) const { return !(*this == S); }
	bool		   operator!=(const char* S) const { return !(*this == S); }
	bool		   operator<(const FString& S) const { return ShimCompareNoCase(**this, *S) < 0; }
	bool		   Equals(const FString& S, ESearchCase::Type Case = ESearchCase::CaseSensitive) const
	{
		return Case == ESearchCase::CaseSensitive ? Text == S.Text : *this == S;
	}
	bool Contains(const FString& S, ESearchCase::Type Case = ESearchCase::IgnoreCase) const
	{
		return Case == ESearchCase::CaseSensitive ? Text.find(S.Text) != std::string::npos : Lower(Text).find(Lower(S.Text)) != std::string::npos;
	}
	bool StartsWith(const FString& S, ESearchCase::Type Case = ESearchCase::IgnoreCase) const
	{
		return Case == ESearchCase::CaseSensitive ? Text.compare(0, S.Text.size(), S.Text) == 0
												  : Lower(Text).compare(0, S.Text.size(), Lower(S.Text)) == 0;
	}
	bool EndsWith(const FString& S, ESearchCase::Type Case = ESearchCase::IgnoreCase) const
	{
		return Text.size() >= S.Text.size() && FString(Text.substr(Text.size() - S.Text.size())).StartsWith(S, Case);
	}
	FString ToLower() const { return FString(Lower(Text)); }
	FString ToUpper() const
	{
		std::string S = Text;
		for (char& C : S)
		{
			C = static_cast<char>(std::toupper(static_cast<unsigned char>(C)));
		}
		return FString(S);
	}
	FString TrimStartAndEnd() const
	{
		const std::size_t A = Text.find_first_not_of(" \t\r\n"), B = Text.find_last_not_of(" \t\r\n");
		return A == std::string::npos ? FString() : FString(Text.substr(A, B - A + 1));
	}
	int32 Find(const FString& S, ESearchCase::Type Case = ESearchCase::IgnoreCase) const
	{
		const std::size_t At = Case == ESearchCase::CaseSensitive ? Text.find(S.Text) : Lower(Text).find(Lower(S.Text));
		return At == std::string::npos ? INDEX_NONE : static_cast<int32>(At);
	}
	bool FindChar(char C, int32& At) const
	{
		const std::size_t F = Text.find(C);
		At = F == std::string::npos ? INDEX_NONE : static_cast<int32>(F);
		return F != std::string::npos;
	}
	bool FindLastChar(char C, int32& At) const
	{
		const std::size_t F = Text.rfind(C);
		At = F == std::string::npos ? INDEX_NONE : static_cast<int32>(F);
		return F != std::string::npos;
	}
	template <typename A>
	int32 ParseIntoArray(TArray<FString, A>& Out, const char* By, bool bCull = true) const
	{
		Out.Reset();
		const std::string D(By);
		for (std::size_t At = 0; At <= Text.size();)
		{
			std::size_t End = Text.find(D, At);
			End = End == std::string::npos ? Text.size() : End;
			if (End > At || !bCull)
			{
				Out.Add(FString(Text.substr(At, End - At)));
			}
			At = End + D.size();
		}
		return Out.Num();
	}
	static FString FromInt(int32 V) { return Printf("%d", V); }
	static FString SanitizeFloat(double V) { return Printf("%g", V); }
	template <typename... Args>
	void Appendf(const char* Fmt, Args... A)
	{
		*this += Printf(Fmt, A...);
	}
	void Append(const FString& S) { *this += S; }
	void RemoveFromEnd(const FString& S) { Text = EndsWith(S) ? Text.substr(0, Text.size() - S.Text.size()) : Text; }
	bool RemoveFromStart(const FString& S)
	{
		const bool b = StartsWith(S);
		Text = b ? Text.substr(S.Text.size()) : Text;
		return b;
	}
	char	operator[](int32 i) const { return Text[i]; }
	FString Right(int32 N) const { return FString(N >= Len() ? Text : Text.substr(Text.size() - N)); }
	FString LeftChop(int32 N) const { return Left(FMath::Max(0, Len() - N)); }
	FString RightChop(int32 N) const { return Mid(N); }
	bool	IsNumeric() const
	{
		char* End = nullptr;
		std::strtod(Text.c_str(), &End);
		return !Text.empty() && End && *End == 0;
	}
	int32 ReplaceInline(const char* What, const char* With, ESearchCase::Type = ESearchCase::IgnoreCase)
	{
		*this = Replace(What, With);
		return 1;
	}
	FString Replace(const char* What, const char* With) const
	{
		std::string		  Out = Text;
		const std::string A(What), B(With);
		for (std::size_t At = A.empty() ? std::string::npos : Out.find(A); At != std::string::npos; At = Out.find(A, At + B.size()))
		{
			Out.replace(At, A.size(), B);
		}
		return FString(Out);
	}
	FString			   Left(int32 N) const { return FString(Text.substr(0, N)); }
	FString			   Mid(int32 At, int32 N = std::numeric_limits<int32>::max()) const { return At >= Len() ? FString() : FString(Text.substr(At, N)); }
	const std::string& Str() const { return Text; }

private:
	static std::string Lower(std::string S)
	{
		for (char& C : S)
		{
			C = static_cast<char>(std::tolower(static_cast<unsigned char>(C)));
		}
		return S;
	}
	/** A format without arguments: only its %% mean anything. */
	static std::string Unescape(const char* Fmt)
	{
		std::string Out;
		for (; *Fmt; ++Fmt)
		{
			Out += *Fmt;
			Fmt += Fmt[0] == '%' && Fmt[1] == '%' ? 1 : 0;
		}
		return Out;
	}
	std::string Text;
};

inline std::size_t ShimHashNoCase(const FString& S)
{
	std::size_t H = 1469598103934665603ull;
	for (const char* C = *S; *C; ++C)
	{
		H = (H ^ static_cast<std::size_t>(std::tolower(static_cast<unsigned char>(*C)))) * 1099511628211ull;
	}
	return H;
}

class FName
{
public:
	FName() = default;
	FName(const char* S)
		: Text(S && ShimCompareNoCase(S, "None") ? S : "") {}
	explicit FName(const FString& S)
		: FName(*S) {}
	bool	IsNone() const { return Text.empty(); }
	bool	IsValid() const { return true; }
	bool	LexicalLess(const FName& O) const { return ShimCompareNoCase(Text.c_str(), O.Text.c_str()) < 0; }
	FString ToString() const { return IsNone() ? FString("None") : FString(Text); }
	bool	operator==(const FName& O) const { return ShimCompareNoCase(Text.c_str(), O.Text.c_str()) == 0; }
	bool	operator!=(const FName& O) const { return !(*this == O); }

private:
	std::string Text;
};
inline const FName NAME_None;
template <>
struct TShimHash<FString>
{
	std::size_t operator()(const FString& S) const { return ShimHashNoCase(S); }
};
template <>
struct TShimHash<FName>
{
	std::size_t operator()(const FName& N) const { return ShimHashNoCase(N.ToString()); }
};
enum ENameNoneShim
{
};

// --- Archives -------------------------------------------------------------------

/** Bytes read or written one number after another, as Unreal's memory archives have them (a TArray: its length, then its elements). */
class FArchive
{
public:
	bool IsLoading() const { return bLoading; }
	bool IsError() const { return bError; }
	void Serialize(void* P, std::size_t N)
	{
		if (!bLoading)
		{
			Bytes.insert(Bytes.end(), static_cast<const uint8*>(P), static_cast<const uint8*>(P) + N);
		}
		else if (bError || At + N > Bytes.size())
		{
			bError = true;
			std::memset(P, 0, N);
		}
		else
		{
			std::memcpy(P, Bytes.data() + At, N);
			At += N;
		}
	}
	std::vector<uint8> Bytes;
	std::size_t		   At = 0;
	bool			   bLoading = false;
	bool			   bError = false;
};
template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T> && !std::is_same_v<T, bool>>>
FArchive& operator<<(FArchive& Ar, T& V)
{
	Ar.Serialize(&V, sizeof(T));
	return Ar;
}
inline FArchive& operator<<(FArchive& Ar, bool& V)
{
	uint32 B = V ? 1 : 0; // four bytes, as Unreal's
	Ar << B;
	V = B != 0;
	return Ar;
}
inline FArchive& operator<<(FArchive& Ar, FVector2D& V)
{
	return Ar << V.X << V.Y;
}
inline FArchive& operator<<(FArchive& Ar, FVector& V)
{
	return Ar << V.X << V.Y << V.Z;
}
template <typename T, typename A>
FArchive& operator<<(FArchive& Ar, TArray<T, A>& V)
{
	int32 N = V.Num();
	Ar << N;
	if (Ar.IsLoading())
	{
		if (N < 0 || static_cast<std::size_t>(N) > Ar.Bytes.size())
		{
			Ar.bError = true;
			return Ar;
		}
		V.SetNum(N);
	}
	for (T& X : V)
	{
		Ar << X;
	}
	return Ar;
}
/** Packed 32 to a word, as Unreal's. */
template <typename A>
FArchive& operator<<(FArchive& Ar, TBitArray<A>& V)
{
	int32 N = V.Num();
	Ar << N;
	if (N < 0 || (Ar.IsLoading() && static_cast<std::size_t>(N) / 8 > Ar.Bytes.size()))
	{
		Ar.bError = true;
		return Ar;
	}
	if (Ar.IsLoading())
	{
		V.Init(false, N);
	}
	for (int32 i = 0; i < N; i += 32)
	{
		uint32 Word = 0;
		for (int32 b = 0; b < 32 && i + b < N; ++b)
		{
			Word |= V[i + b] ? 1u << b : 0u;
		}
		Ar << Word;
		for (int32 b = 0; b < 32 && i + b < N; ++b)
		{
			V[i + b] = (Word >> b) & 1u;
		}
	}
	return Ar;
}

// --- The log ----------------------------------------------------------------------

namespace ShimLogLevel
{
	enum
	{
		Fatal = 0,
		Error = 1,
		Warning = 2,
		Display = 3,
		Log = 4,
		Verbose = 5,
		VeryVerbose = 6
	};
} // namespace ShimLogLevel
inline int	GShimLog = 1;
inline void ShimLogLine(const char* Category, const FString& Line)
{
	std::fprintf(stderr, "%s: %s\n", Category, *Line);
}

#include "HAL/PlatformTime.h"
#include "ShimEngine.h"
#include "Math/Transform.h"
#include "ShimImport.h"
#include "ShimTable.h"
