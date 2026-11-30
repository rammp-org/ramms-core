// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "RammsControlTypes.h"
#include "RammsControlInputMap.h"
#include "RammsControlInputComponent.generated.h"

class APlayerController;
class UEnhancedInputComponent;
class UEnhancedInputLocalPlayerSubsystem;
class UInputAction;
class UInputMappingContext;
struct FInputActionInstance;

/**
 * Keyboard / gamepad -> the robot's control surface, through Enhanced Input.
 *
 * Put it on a pawn that has a control sink (its URammsRobotControlSurfaceComponent)
 * and give it one or more URammsControlInputMap assets. Whenever the pawn is
 * possessed by a local player it adds each map's mapping context, binds every
 * action in the map and forwards to the sink with Source = Keyboard, or
 * Gamepad for an action a gamepad key drives: Axis bindings set the axis and
 * release it on Completed, Stick bindings too, their X following the drive
 * mode's pairing, Action bindings fire once per press, when the action first
 * triggers (so a Hold trigger on the mapping makes a button need holding),
 * IncrementRate bindings move a Position / Velocity target at a rate while
 * held. It unbinds and releases everything on unpossess. Nothing is wired by
 * name: the map speaks control Ids, so the same component and the same
 * context serve every robot family.
 *
 * A stick held off centre when the surface changes what one of its axes
 * drives (X from strafe to turn, as a switch from a holonomic mode to a
 * differential one does) sends that axis nothing until it comes back to
 * centre: a stick held sideways to strafe does not become a turn. A control
 * on the surface only counts, so a mode where the stick drives nothing and
 * back is such a change too. What a binding commanded and no longer drives is
 * released then (unless another binding holds it), and letting go of a
 * binding releases only what it commanded. A stick or axis binding held when
 * the surface asks a control it drives to come back to centre
 * (URammsRobotControlSurfaceComponent::RequireCentre -- a curb crossing
 * handing the robot back with the stick held back of centre) waits so too,
 * on that control, and lets go of what it held there. Bindings on the same control
 * combine: it gets the largest value any of them sends, so a held key and a
 * stick do not overwrite each other with zeros.
 *
 * InjectAction lets touch panels and tests feed an action as if a key were
 * held, through the same path.
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API URammsControlInputComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	URammsControlInputComponent();

	/** The maps to apply; each carries its mapping context and bindings. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Input")
	TArray<TObjectPtr<URammsControlInputMap>> InputMaps;

	/** Reported to the sink for arbitration. Keyboard, the default, stands for
	 *  the player's own devices: an action a gamepad key drives (and no
	 *  keyboard key) reports Gamepad. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Input")
	ERammsControlSource Source = ERammsControlSource::Keyboard;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Input")
	bool bLogCommands = false;

	/** True while bound to a local player's Enhanced Input component. */
	UFUNCTION(BlueprintPure, Category = "Control Input")
	bool IsBound() const { return BoundInputComponent.IsValid(); }

	/** Feed Action with Value for HoldSeconds (0 = this tick only), as if its
	 *  key were held — the path touch buttons and tests use. Blueprint-callable,
	 *  so an action it fires is not taken for the robot's own controls: for the
	 *  robot's stops it is asked as a script (it may set one, and may not undo
	 *  a person's). Only a key of the player's fires an Action control through
	 *  IRammsControlSink::TriggerAtControls. */
	UFUNCTION(BlueprintCallable, Category = "Control Input")
	void InjectAction(const UInputAction* Action, FVector Value, float HoldSeconds = 0.0f);

	/** InjectAction by the action asset's name (e.g. "IA_Ramms_Drive"), looked up
	 *  in the maps' bindings. Returns false when no map binds it. */
	UFUNCTION(BlueprintCallable, Category = "Control Input")
	bool InjectActionByName(FName ActionName, FVector Value, float HoldSeconds = 0.0f);

	/** Names of the actions bound right now (diagnostics). */
	UFUNCTION(BlueprintPure, Category = "Control Input")
	TArray<FName> GetBoundActionNames() const;

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

protected:
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	/** A value a binding sends a control, and as whom. */
	struct FCommand
	{
		float				Value = 0.0f;
		ERammsControlSource Source = ERammsControlSource::Keyboard;
	};

	/** One map binding resolved against the sink's surface. */
	struct FSlot
	{
		TWeakObjectPtr<const URammsControlInputMap> Map;
		int32										Index = INDEX_NONE;
		TArray<FName>								Ids[3]; // X / Y / Z targets after wildcard expansion
		bool										bHeld = false;
		bool										bFired = false;
		bool										bAwaitCentre[3] = { false, false, false };
		TMap<FName, int32>							CentreSeen;									 // the surface's centre requests per control, as last seen
		TMap<FName, FCommand>						Commanded;									 // what it drives and holds, at its last value
		ERammsControlSource							PressSource = ERammsControlSource::Keyboard; // the device that pressed it
		bool										bPressedOnDevice = false;					 // pressed by a key of the player's, not injected
	};

	struct FInjection
	{
		TWeakObjectPtr<const UInputAction> Action;
		FVector							   Value = FVector::ZeroVector;
		double							   Until = 0.0;
	};

	void	 TryBind();
	void	 Unbind();
	void	 ResolveSlots();
	UObject* ResolveSink();
	bool	 SurfaceAxis(FName Id, FRammsControlAxis& Out) const;
	void	 OnStarted(int32 Slot, const FInputActionInstance& Instance);
	void	 OnTriggered(int32 Slot, const FInputActionInstance& Instance);
	void	 OnCompleted(int32 Slot, const FInputActionInstance& Instance);
	float	 Component(const FVector& V, int32 Axis) const { return Axis == 0 ? static_cast<float>(V.X) : (Axis == 1 ? static_cast<float>(V.Y) : static_cast<float>(V.Z)); }

	/** Who drives Slot's action: Gamepad when a gamepad key mapped to it is off
	 *  rest and no keyboard key is down, Source when a keyboard key is; with
	 *  neither, the device that pressed it (Source when none did). */
	ERammsControlSource SourceOf(const FSlot& Slot) const;
	bool				DeviceOf(const FSlot& Slot, ERammsControlSource& OutSource) const; // false: no mapped key is active
	/** A key of the player's (keyboard, gamepad) mapped to Slot's action is down or off rest now: the action comes
	 *  from the robot's own controls, not from InjectAction (which Blueprints and tests call). */
	bool IsOnDevice(const FSlot& Slot) const;

	/** Slot sends Id Value: the control gets the largest value any binding
	 *  holding it sends (MergedCommand), so a key and a stick on one control
	 *  combine instead of overwriting each other. False when the sink refuses. */
	bool Command(FSlot& Slot, FName Id, float Value, ERammsControlSource From);
	bool MergedCommand(FName Id, FCommand& Out) const;

	/** Slot no longer drives Id: the others holding it drive it on, else it is
	 *  released. */
	void LetGo(FSlot& Slot, FName Id);

	/** The centre requests (URammsRobotControlSurfaceComponent::RequireCentre)
	 *  made of what Slot drives since it last looked: held, the axis waits for
	 *  centre (RammsControlInput::TakeCentreRequest) and lets go of it. */
	void TakeCentreRequests(FSlot& Slot);

	UPROPERTY(Transient)
	TObjectPtr<UObject> Sink; // implements IRammsControlSink (+ IRammsControlSurfaceProvider)

	TWeakObjectPtr<UEnhancedInputComponent>			   BoundInputComponent;
	TWeakObjectPtr<APlayerController>				   BoundPC;
	TWeakObjectPtr<UEnhancedInputLocalPlayerSubsystem> BoundSubsystem;
	TArray<uint32>									   BindingHandles;
	/** Mapping contexts this component added (so unbinding removes only those, not ones others own). */
	TArray<TWeakObjectPtr<const UInputMappingContext>> AddedContexts;
	TArray<FSlot>									   Slots;
	TMap<FName, float>								   IncrementTargets;
	TMap<FName, ERammsControlSource>				   HeldAxes; // and the source each is held as
	TArray<FInjection>								   Injections;
	int32											   SurfaceVersionSeen = -1;
	mutable FRammsControlSurface					   CachedSurface;
};
