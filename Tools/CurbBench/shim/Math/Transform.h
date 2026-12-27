// Rotators, rotation matrices and transforms, as Unreal has them (left-handed, X forward, Z up; degrees).
#pragma once
#include "CoreMinimal.h"

struct FRotator
{
	double Pitch = 0.0;
	double Yaw = 0.0;
	double Roll = 0.0;

	static const FRotator ZeroRotator;

	constexpr FRotator() = default;
	explicit constexpr FRotator(EForceInit) {}
	constexpr FRotator(double P, double Y, double R)
		: Pitch(P), Yaw(Y), Roll(R) {}
	explicit FRotator(const FQuat& Q)
		: FRotator(Q.Rotator()) {}
	static double ClampAxis(double A)
	{
		A = std::fmod(A, 360.0);
		return A < 0.0 ? A + 360.0 : A;
	}
	static double NormalizeAxis(double A)
	{
		A = ClampAxis(A);
		return A > 180.0 ? A - 360.0 : A;
	}
	FRotator GetNormalized() const { return FRotator(NormalizeAxis(Pitch), NormalizeAxis(Yaw), NormalizeAxis(Roll)); }
	void	 Normalize() { *this = GetNormalized(); }
	FQuat	 Quaternion() const
	{
		const double H = UE_DOUBLE_PI / 360.0;
		const double SP = std::sin(std::fmod(Pitch, 360.0) * H), CP = std::cos(std::fmod(Pitch, 360.0) * H);
		const double SY = std::sin(std::fmod(Yaw, 360.0) * H), CY = std::cos(std::fmod(Yaw, 360.0) * H);
		const double SR = std::sin(std::fmod(Roll, 360.0) * H), CR = std::cos(std::fmod(Roll, 360.0) * H);
		return FQuat(CR * SP * SY - SR * CP * CY, -CR * SP * CY - SR * CP * SY, CR * CP * SY - SR * SP * CY, CR * CP * CY + SR * SP * SY);
	}
	FVector	 Vector() const { return Quaternion().RotateVector(FVector(1.0, 0.0, 0.0)); }
	FVector	 RotateVector(const FVector& V) const { return Quaternion().RotateVector(V); }
	FVector	 UnrotateVector(const FVector& V) const { return Quaternion().UnrotateVector(V); }
	bool	 IsNearlyZero(double T = 1e-4) const { return std::fabs(NormalizeAxis(Pitch)) <= T && std::fabs(NormalizeAxis(Yaw)) <= T && std::fabs(NormalizeAxis(Roll)) <= T; }
	FRotator operator+(const FRotator& R) const { return FRotator(Pitch + R.Pitch, Yaw + R.Yaw, Roll + R.Roll); }
	FRotator operator-(const FRotator& R) const { return FRotator(Pitch - R.Pitch, Yaw - R.Yaw, Roll - R.Roll); }
	FRotator operator*(double S) const { return FRotator(Pitch * S, Yaw * S, Roll * S); }
	FString	 ToString() const { return FString::Printf("P=%f Y=%f R=%f", Pitch, Yaw, Roll); }
};
inline const FRotator FRotator::ZeroRotator{ 0.0, 0.0, 0.0 };

inline FRotator FQuat::Rotator() const
{
	const double S = Z * X - W * Y;
	const double YawY = 2.0 * (W * Z + X * Y);
	const double YawX = 1.0 - 2.0 * (Y * Y + Z * Z);
	const double Deg = 180.0 / UE_DOUBLE_PI;
	const double Yaw = std::atan2(YawY, YawX) * Deg;
	if (S < -0.4999995)
	{
		return FRotator(-90.0, Yaw, FRotator::NormalizeAxis(-Yaw - 2.0 * std::atan2(X, W) * Deg));
	}
	if (S > 0.4999995)
	{
		return FRotator(90.0, Yaw, FRotator::NormalizeAxis(Yaw - 2.0 * std::atan2(X, W) * Deg));
	}
	return FRotator(std::asin(2.0 * S) * Deg, Yaw, std::atan2(-2.0 * (W * X + Y * Z), 1.0 - 2.0 * (X * X + Y * Y)) * Deg);
}

enum class EAxis
{
	X,
	Y,
	Z
};
/** Three axes, a row each. */
struct FMatrix
{
	FVector Axis[3] = { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };
	FMatrix() = default;
	FMatrix(const FVector& X, const FVector& Y, const FVector& Z, const FVector&)
		: Axis{ X, Y, Z } {}
	FVector GetScaledAxis(EAxis A) const { return Axis[static_cast<int>(A)]; }
	FVector GetUnitAxis(EAxis A) const { return GetScaledAxis(A).GetSafeNormal(); }
	FVector TransformVector(const FVector& V) const { return Axis[0] * V.X + Axis[1] * V.Y + Axis[2] * V.Z; }
	FQuat	ToQuat() const
	{
		const double M[3][3] = { { Axis[0].X, Axis[0].Y, Axis[0].Z }, { Axis[1].X, Axis[1].Y, Axis[1].Z }, { Axis[2].X, Axis[2].Y, Axis[2].Z } };
		const double Tr = M[0][0] + M[1][1] + M[2][2];
		if (Tr > 0.0)
		{
			const double Inv = 1.0 / std::sqrt(Tr + 1.0), S = 0.5 * Inv;
			return FQuat((M[1][2] - M[2][1]) * S, (M[2][0] - M[0][2]) * S, (M[0][1] - M[1][0]) * S, 0.5 / Inv);
		}
		int i = M[1][1] > M[0][0] ? 1 : 0;
		i = M[2][2] > M[i][i] ? 2 : i;
		const int	 j = (i + 1) % 3, k = (i + 2) % 3;
		const double Inv = 1.0 / std::sqrt(M[i][i] - M[j][j] - M[k][k] + 1.0), S = 0.5 * Inv;
		double		 Q[4];
		Q[i] = 0.5 / Inv;
		Q[3] = (M[j][k] - M[k][j]) * S;
		Q[j] = (M[i][j] + M[j][i]) * S;
		Q[k] = (M[i][k] + M[k][i]) * S;
		return FQuat(Q[0], Q[1], Q[2], Q[3]);
	}
	FRotator Rotator() const { return ToQuat().Rotator(); }
};
struct FRotationMatrix : FMatrix
{
	explicit FRotationMatrix(const FRotator& R)
	{
		const FQuat Q = R.Quaternion();
		Axis[0] = Q.RotateVector(FVector(1.0, 0.0, 0.0));
		Axis[1] = Q.RotateVector(FVector(0.0, 1.0, 0.0));
		Axis[2] = Q.RotateVector(FVector(0.0, 0.0, 1.0));
	}
	static FMatrix MakeFromXZ(const FVector& X, const FVector& Z) { return Two(X, Z, false); }
	static FMatrix MakeFromXY(const FVector& X, const FVector& Y)
	{
		const FVector A = X.GetSafeNormal();
		const FVector C = (A ^ Y.GetSafeNormal()).GetSafeNormal();
		return FMatrix(A, C ^ A, C, FVector::ZeroVector);
	}
	static FMatrix MakeFromZX(const FVector& Z, const FVector& X)
	{
		const FVector C = Z.GetSafeNormal();
		const FVector B = (C ^ X.GetSafeNormal()).GetSafeNormal();
		return FMatrix(B ^ C, B, C, FVector::ZeroVector);
	}
	static FMatrix MakeFromX(const FVector& X)
	{
		const FVector A = X.GetSafeNormal();
		return Two(A, std::fabs(A.Z) < 1.0 - 1e-4 ? FVector(0.0, 0.0, 1.0) : FVector(1.0, 0.0, 0.0), false);
	}

private:
	static FMatrix Two(const FVector& X, const FVector& Z, bool)
	{
		const FVector A = X.GetSafeNormal();
		const FVector B = (Z.GetSafeNormal() ^ A).GetSafeNormal();
		return FMatrix(A, B, A ^ B, FVector::ZeroVector);
	}
};
using FQuatRotationMatrix = FRotationMatrix;

struct FTransform
{
	static const FTransform Identity;
	FTransform() = default;
	explicit FTransform(const FVector& T)
		: Translation(T) {}
	explicit FTransform(const FQuat& R)
		: Rotation(R) {}
	explicit FTransform(const FRotator& R)
		: Rotation(R.Quaternion()) {}
	FTransform(const FQuat& R, const FVector& T, const FVector& S = FVector(1.0, 1.0, 1.0))
		: Rotation(R), Translation(T), Scale(S) {}
	FTransform(const FRotator& R, const FVector& T, const FVector& S = FVector(1.0, 1.0, 1.0))
		: Rotation(R.Quaternion()), Translation(T), Scale(S) {}
	FVector	 GetLocation() const { return Translation; }
	FVector	 GetTranslation() const { return Translation; }
	FQuat	 GetRotation() const { return Rotation; }
	FRotator Rotator() const { return Rotation.Rotator(); }
	FVector	 GetScale3D() const { return Scale; }
	void	 SetLocation(const FVector& V) { Translation = V; }
	void	 SetTranslation(const FVector& V) { Translation = V; }
	void	 SetRotation(const FQuat& Q) { Rotation = Q; }
	void	 SetScale3D(const FVector& V) { Scale = V; }
	FVector	 TransformPosition(const FVector& V) const { return Rotation.RotateVector(FVector(V.X * Scale.X, V.Y * Scale.Y, V.Z * Scale.Z)) + Translation; }
	FVector	 TransformPositionNoScale(const FVector& V) const { return Rotation.RotateVector(V) + Translation; }
	FVector	 TransformVector(const FVector& V) const { return Rotation.RotateVector(FVector(V.X * Scale.X, V.Y * Scale.Y, V.Z * Scale.Z)); }
	FVector	 TransformVectorNoScale(const FVector& V) const { return Rotation.RotateVector(V); }
	FVector	 InverseTransformPosition(const FVector& V) const
	{
		const FVector U = Rotation.UnrotateVector(V - Translation);
		return FVector(U.X / Scale.X, U.Y / Scale.Y, U.Z / Scale.Z);
	}
	FVector InverseTransformPositionNoScale(const FVector& V) const { return Rotation.UnrotateVector(V - Translation); }
	FVector InverseTransformVectorNoScale(const FVector& V) const { return Rotation.UnrotateVector(V); }
	FVector GetUnitAxis(EAxis A) const { return Rotation.RotateVector(A == EAxis::X ? FVector(1.0, 0.0, 0.0) : A == EAxis::Y ? FVector(0.0, 1.0, 0.0)
																															 : FVector(0.0, 0.0, 1.0)); }
	FQuat	InverseTransformRotation(const FQuat& Q) const { return Rotation.Inverse() * Q; }
	/** A * B: first A, then B (scales taken as 1). */
	FTransform operator*(const FTransform& B) const { return FTransform(B.Rotation * Rotation, B.TransformPosition(Translation), Scale); }
	FTransform GetRelativeTransform(const FTransform& B) const { return FTransform(B.Rotation.Inverse() * Rotation, B.InverseTransformPosition(Translation), Scale); }
	FTransform Inverse() const { return FTransform(Rotation.Inverse(), Rotation.UnrotateVector(Translation * -1.0)); }

private:
	FQuat	Rotation;
	FVector Translation = FVector(0.0, 0.0, 0.0);
	FVector Scale = FVector(1.0, 1.0, 1.0);
};
inline const FTransform FTransform::Identity;
