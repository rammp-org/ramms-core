// The stand-in for Unreal (shim/) against what Unreal does, where it can be written down: the planner's own tests run on it, and would
// not say that it is wrong.
#include "GameFramework/Actor.h"
#include "Math/Transform.h"
#include "Misc/Optional.h"
#include "TimerManager.h"

#include <cstdio>
#include <functional>
#include <string>

namespace
{
	int GFailed = 0, GRan = 0;

	void Say(const char* What, bool bOk)
	{
		++GRan;
		GFailed += bOk ? 0 : 1;
		if (!bOk)
		{
			std::printf("FAIL  %s\n", What);
		}
	}
	void Same(const char* What, const FVector& A, const FVector& B)
	{
		char Line[200];
		std::snprintf(Line, sizeof(Line), "%s: %.4f %.4f %.4f, not %.4f %.4f %.4f", What, A.X, A.Y, A.Z, B.X, B.Y, B.Z);
		Say(Line, (A - B).Size() < 1e-9);
	}
	/** What Unreal stops on is an exception. */
	void Stops(const char* What, const std::function<void()>& Do)
	{
		bool bStopped = false;
		try
		{
			Do();
		}
		catch (const std::logic_error&)
		{
			bStopped = true;
		}
		Say((std::string(What) + " goes on").c_str(), bStopped);
	}

	struct FKeyed
	{
		int	 Key;
		char Name;
	};
	std::string Sorted(std::initializer_list<FKeyed> L)
	{
		TArray<FKeyed> A;
		for (const FKeyed& K : L)
		{
			A.Add(K);
		}
		A.Sort([](const FKeyed& X, const FKeyed& Y) { return X.Key < Y.Key; });
		std::string Out;
		for (const FKeyed& K : A)
		{
			Out += K.Name;
		}
		return Out;
	}

	void Arrays()
	{
		// The order Unreal's Sort leaves equals in (a few elements: the greatest, of equals the first, is swapped to the end, and so on),
		// worked out by hand.
		Say("sort: two equal change places", Sorted({ { 1, 'a' }, { 1, 'b' } }) == "ba");
		Say("sort: one less among three equal", Sorted({ { 1, 'a' }, { 1, 'b' }, { 0, 'c' }, { 1, 'd' } }) == "cbda");
		Say("sort: two pairs", Sorted({ { 2, 'a' }, { 1, 'b' }, { 2, 'c' }, { 1, 'd' } }) == "bdca");
		Say("sort: none equal", Sorted({ { 3, 'a' }, { 1, 'b' }, { 2, 'c' } }) == "bca");

		TArray<int32> Three = { 1, 2, 3 };
		Stops("[3] of three", [&] { (void)Three[3]; });
		Stops("[-1] of three", [&] { (void)Three[-1]; });
		Stops("RemoveAt(5) of three", [&] { Three.RemoveAt(5); });
		Stops("RemoveAt(-1) of three", [&] { Three.RemoveAt(-1); });
		Stops("RemoveAt(2, 2) of three", [&] { Three.RemoveAt(2, 2); });
		Stops("RemoveAtSwap(3) of three", [&] { Three.RemoveAtSwap(3); });
		Stops("Insert at 5 of three", [&] { Three.Insert(9, 5); });
		Stops("Last of none", [] { (void)TArray<int32>().Last(); });
		Stops("Pop of none", [] { TArray<int32>().Pop(); });
		Say("three are left as they were", Three.Num() == 3 && Three[0] == 1 && Three[2] == 3);
		Three.RemoveAt(0);
		Three.Insert(7, 1);
		Say("one out and one in", Three.Num() == 3 && Three[0] == 2 && Three[1] == 7 && Three[2] == 3);
		Stops("Slice(2, 9) of three", [&] { (void)TArrayView<int32>(Three).Slice(2, 9); });
		Stops("the value of an option that has none", [] { (void)TOptional<int32>().GetValue(); });
		TMap<int32, int32> Map;
		Map.Add(1, 2);
		Stops("a map's value of a key it has not", [&] { (void)Map[7]; });
		Stops("FindChecked of a key it has not", [&] { (void)Map.FindChecked(7); });
		TBitArray<> Bits;
		Bits.Init(true, 4);
		Stops("bit 4 of four", [&] { (void)Bits[4]; });
	}

	void Turns()
	{
		// Pitch lifts X, yaw turns it toward Y, roll drops Y: left-handed, as FRotationMatrix writes its rows out.
		const FVector X(1.0, 0.0, 0.0), Y(0.0, 1.0, 0.0), Z(0.0, 0.0, 1.0);
		Same("yaw 90: X to Y", FRotator(0.0, 90.0, 0.0).RotateVector(X), Y);
		Same("pitch 90: X up", FRotator(90.0, 0.0, 0.0).RotateVector(X), Z);
		Same("roll 90: Y down", FRotator(0.0, 0.0, 90.0).RotateVector(Y), Z * -1.0);
		for (const FRotator& R : { FRotator(30.0, 40.0, 50.0), FRotator(-70.0, 170.0, -20.0), FRotator(5.0, -95.0, 130.0) })
		{
			const double  D = UE_DOUBLE_PI / 180.0;
			const double  SP = std::sin(R.Pitch * D), CP = std::cos(R.Pitch * D), SY = std::sin(R.Yaw * D), CY = std::cos(R.Yaw * D), SR = std::sin(R.Roll * D), CR = std::cos(R.Roll * D);
			const FVector Rows[3] = { FVector(CP * CY, CP * SY, SP), FVector(SR * SP * CY - CR * SY, SR * SP * SY + CR * CY, -SR * CP),
				FVector(-(CR * SP * CY + SR * SY), CY * SR - CR * SP * SY, CR * CP) };
			Same("a rotator's X", R.RotateVector(X), Rows[0]);
			Same("a rotator's Y", R.RotateVector(Y), Rows[1]);
			Same("a rotator's Z", R.RotateVector(Z), Rows[2]);
			const FRotator Back = R.Quaternion().Rotator();
			Same("a rotator there and back", FVector(Back.Pitch, Back.Yaw, Back.Roll), FVector(R.Pitch, R.Yaw, R.Roll));
			Same("a matrix' quaternion", FRotationMatrix(R).ToQuat().RotateVector(FVector(1.0, 2.0, 3.0)), R.RotateVector(FVector(1.0, 2.0, 3.0)));
		}
		// Quaternions: A * B turns by B first.
		const FQuat Yaw = FRotator(0.0, 90.0, 0.0).Quaternion(), Pitch = FRotator(90.0, 0.0, 0.0).Quaternion();
		Same("B first, then A", (Yaw * Pitch).RotateVector(X), Yaw.RotateVector(Pitch.RotateVector(X)));
		Same("not A first", (Yaw * Pitch).RotateVector(X), Z);
		const FMatrix XZ = FRotationMatrix::MakeFromXZ(FVector(2.0, 0.0, 0.0), FVector(1.0, 0.0, 3.0));
		Same("MakeFromXZ: X kept", XZ.GetScaledAxis(EAxis::X), X);
		Same("MakeFromXZ: Y to the right", XZ.GetScaledAxis(EAxis::Y), Y);
		Same("MakeFromXZ: Z square to X", XZ.GetScaledAxis(EAxis::Z), Z);
		Same("MakeFromZX", FRotationMatrix::MakeFromZX(Z, FVector(3.0, 0.0, 1.0)).GetScaledAxis(EAxis::Y), Y);
		Same("MakeFromXY", FRotationMatrix::MakeFromXY(X, FVector(1.0, 3.0, 0.0)).GetScaledAxis(EAxis::Z), Z);
	}

	void Transforms()
	{
		// Transforms: A * B is A, then B.
		const FTransform A(FRotator(10.0, 20.0, 30.0).Quaternion(), FVector(1.0, 2.0, 3.0)), B(FRotator(-40.0, 100.0, 5.0).Quaternion(), FVector(-7.0, 0.5, 2.0));
		const FVector	 P(4.0, -5.0, 6.0);
		Same("A, then B", (A * B).TransformPosition(P), B.TransformPosition(A.TransformPosition(P)));
		Same("A as B has it, then B", (A.GetRelativeTransform(B) * B).TransformPosition(P), A.TransformPosition(P));
		Same("there and back", A.InverseTransformPosition(A.TransformPosition(P)), P);
		Same("the inverse", A.Inverse().TransformPosition(P), A.InverseTransformPosition(P));
	}

	void Numbers()
	{
		Say("RoundToInt of a half goes up", FMath::RoundToInt(2.5) == 3 && FMath::RoundToInt(-2.5) == -2);
		Say("UnwindDegrees", std::fabs(FMath::UnwindDegrees(190.0) + 170.0) < 1e-9 && std::fabs(FMath::UnwindDegrees(-190.0) - 170.0) < 1e-9);
		Say("FInterpConstantTo goes no further", FMath::FInterpConstantTo(0.0, 1.0, 1.0, 5.0) == 1.0);
		Say("GetSafeNormal of next to nothing", FVector(1e-9, 0.0, 0.0).GetSafeNormal().IsZero());
		Say("names are the same in any case", FName("Wheel_L") == FName("wheel_l"));
	}

	void Ticks()
	{
		UWorld		 World;
		int			 Rang = 0;
		FTimerHandle Loop, Once;
		World.GetTimerManager().SetTimer(
			Loop, [&] { ++Rang; }, 0.1f, true);
		World.GetTimerManager().SetTimer(
			Once, [&] { Rang += 100; }, 0.15f, false);
		for (int i = 0; i < 4; ++i)
		{
			World.GetTimerManager().Tick(0.1f + 1e-6f);
		}
		Say("a timer that comes round, and one that does not", Rang == 104);
		World.GetTimerManager().ClearTimer(Loop);
		World.GetTimerManager().Tick(1.0f);
		Say("a timer that is cleared", Rang == 104);
		UActorComponent C;
		Stops("a component that ticks slower than its frame", [&] { C.SetComponentTickInterval(0.5f); });
		Stops("a tick after an actor's", [&] { C.AddTickPrerequisiteActor(nullptr); });
	}
} // namespace

int main()
{
	Arrays();
	Turns();
	Transforms();
	Numbers();
	Ticks();
	std::printf("%d of %d hold\n", GRan - GFailed, GRan);
	return GFailed ? 1 : 0;
}
