// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsControlInputComponent.h"
#include "RammsControlInputResolve.h"
#include "RammsRobotControlSurfaceComponent.h"
#include "RammsControlSink.h"
#include "RammsControlSurfaceProvider.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"

void RammsControlInput::ResolveStick(const FRammsControlSurface& Surface, FName ControlIdY, TArray<FName> (&Ids)[3])
{
	// X: whatever the surface pairs with Y's control -- the live drive mode's
	// own stick -- else ControlId's; Z: only what X and Y do not already feed.
	const FRammsControlAxis* Y = Surface.Find(ControlIdY);
	if (Y && !Y->PairedAxis.IsNone() && Surface.Find(Y->PairedAxis))
	{
		Ids[0] = { Y->PairedAxis };
	}
	// Only controls on the surface: one that leaves it (the low-level mode
	// drives nothing) and comes back is a change, which a held stick waits out.
	for (TArray<FName>& Axis : Ids)
	{
		Axis.RemoveAll([&Surface](const FName& Id) { return !Surface.Find(Id); });
	}
	Ids[2].RemoveAll([&Ids](const FName& Id) { return Ids[0].Contains(Id) || Ids[1].Contains(Id); });
}

float RammsControlInput::StepCentre(bool& bAwait, float Value)
{
	if (!bAwait)
	{
		return Value;
	}
	bAwait = FMath::Abs(Value) > CentreBand;
	return 0.0f;
}

bool RammsControlInput::TakeCentreRequest(int32 Requests, int32& InOutSeen, bool bHeld, bool& bAwait)
{
	if (Requests == InOutSeen)
	{
		return false;
	}
	InOutSeen = Requests;
	if (!bHeld)
	{
		return false;
	}
	bAwait = true;
	return true;
}

URammsControlInputComponent::URammsControlInputComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void URammsControlInputComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	Unbind();
	Super::EndPlay(EndPlayReason);
}

UObject* URammsControlInputComponent::ResolveSink()
{
	if (Sink)
	{
		return Sink;
	}
	if (const AActor* Owner = GetOwner())
	{
		TArray<UActorComponent*> Components;
		Owner->GetComponents(Components);
		for (UActorComponent* C : Components)
		{
			if (C && C->GetClass()->ImplementsInterface(URammsControlSink::StaticClass()))
			{
				Sink = C;
				break;
			}
		}
	}
	return Sink;
}

bool URammsControlInputComponent::SurfaceAxis(FName Id, FRammsControlAxis& Out) const
{
	if (const FRammsControlAxis* Axis = CachedSurface.Find(Id))
	{
		Out = *Axis;
		return true;
	}
	return false;
}

void URammsControlInputComponent::ResolveSlots()
{
	// Expand every binding's control Ids against the sink's current surface
	// (wildcards included); redone when the surface version changes.
	if (!Sink || !Sink->GetClass()->ImplementsInterface(URammsControlSurfaceProvider::StaticClass()))
	{
		return;
	}
	const int32 Version = IRammsControlSurfaceProvider::Execute_GetControlSurfaceVersion(Sink);
	if (Version == SurfaceVersionSeen && Slots.Num() > 0)
	{
		return;
	}
	SurfaceVersionSeen = Version;
	CachedSurface = IRammsControlSurfaceProvider::Execute_GetControlSurface(Sink);

	auto Expand = [this](FName Pattern) {
		TArray<FName> Out;
		if (Pattern.IsNone())
		{
			return Out;
		}
		const FString P = Pattern.ToString();
		if (!P.Contains(TEXT("*")) && !P.Contains(TEXT("?")))
		{
			Out.Add(Pattern);
			return Out;
		}
		for (const FRammsControlAxis& Axis : CachedSurface.Axes)
		{
			if (Axis.Id.ToString().MatchesWildcard(P))
			{
				Out.Add(Axis.Id);
			}
		}
		return Out;
	};

	// Keep the slot list stable (handles index into it); only refresh targets.
	if (Slots.Num() == 0)
	{
		for (const URammsControlInputMap* Map : InputMaps)
		{
			if (!Map)
			{
				continue;
			}
			for (int32 i = 0; i < Map->Bindings.Num(); ++i)
			{
				FSlot Slot;
				Slot.Map = Map;
				Slot.Index = i;
				Slots.Add(Slot);
			}
		}
	}
	for (FSlot& Slot : Slots)
	{
		const URammsControlInputMap* Map = Slot.Map.Get();
		if (!Map || !Map->Bindings.IsValidIndex(Slot.Index))
		{
			continue;
		}
		const FRammsControlInputBinding& B = Map->Bindings[Slot.Index];
		TArray<FName>					 Ids[3] = { Expand(B.ControlId), Expand(B.ControlIdY), Expand(B.ControlIdZ) };
		const bool						 bStick = B.Mode == ERammsControlInputMode::Stick;
		if (bStick)
		{
			RammsControlInput::ResolveStick(CachedSurface, B.ControlIdY, Ids);
		}
		for (int32 a = 0; a < 3; ++a)
		{
			// A stick held off centre while what it drives changes: nothing to
			// the new control until it has been back to centre.
			if (bStick && Slot.bHeld && Ids[a] != Slot.Ids[a])
			{
				Slot.bAwaitCentre[a] = true;
			}
			Slot.Ids[a] = MoveTemp(Ids[a]);
		}
		// What it commanded and drives no more is let go: a turn carried into
		// a new mode must not outlive the stick that now strafes.
		TArray<FName> Dropped;
		for (const TPair<FName, FCommand>& Held : Slot.Commanded)
		{
			const FName Id = Held.Key;
			if (!Slot.Ids[0].Contains(Id) && !Slot.Ids[1].Contains(Id) && !Slot.Ids[2].Contains(Id))
			{
				Dropped.Add(Id);
			}
		}
		for (const FName& Id : Dropped)
		{
			LetGo(Slot, Id);
		}
	}
}

void URammsControlInputComponent::TakeCentreRequests(FSlot& Slot)
{
	// A stick or axis binding held while a centre is asked of a control it
	// drives (URammsRobotControlSurfaceComponent::RequireCentre: a curb
	// crossing handing back with the stick held back of centre) sends that
	// control nothing more until it has been back to centre -- as when what it
	// drives changes -- and what it held there is let go.
	const URammsRobotControlSurfaceComponent* Surface = Cast<URammsRobotControlSurfaceComponent>(Sink);
	const URammsControlInputMap*			  Map = Slot.Map.Get();
	if (!Surface || !Map || !Map->Bindings.IsValidIndex(Slot.Index))
	{
		return;
	}
	const ERammsControlInputMode Mode = Map->Bindings[Slot.Index].Mode;
	if (Mode != ERammsControlInputMode::Stick && Mode != ERammsControlInputMode::Axis)
	{
		return;
	}
	for (int32 a = 0; a < 3; ++a)
	{
		for (const FName& Id : Slot.Ids[a])
		{
			const int32 Requests = Surface->GetCentreRequests(Id);
			int32*		Seen = Slot.CentreSeen.Find(Id);
			if (!Seen)
			{
				// First seen: what was asked before is nothing to this binding.
				Slot.CentreSeen.Add(Id, Requests);
				continue;
			}
			if (RammsControlInput::TakeCentreRequest(Requests, *Seen, Slot.bHeld, Slot.bAwaitCentre[a]) && Slot.Commanded.Contains(Id))
			{
				LetGo(Slot, Id);
			}
		}
	}
}

bool URammsControlInputComponent::MergedCommand(FName Id, FCommand& Out) const
{
	// The largest value any binding holding it sends: a stick at rest beside
	// a held key (or a stick whose other axis moves) sends 0, which must not
	// cancel the key.
	bool bAny = false;
	for (const FSlot& Slot : Slots)
	{
		if (const FCommand* C = Slot.Commanded.Find(Id))
		{
			if (!bAny || FMath::Abs(C->Value) > FMath::Abs(Out.Value))
			{
				Out = *C;
			}
			bAny = true;
		}
	}
	return bAny;
}

bool URammsControlInputComponent::Command(FSlot& Slot, FName Id, float Value, ERammsControlSource From)
{
	Slot.Commanded.Add(Id, { Value, From });
	FCommand Merged;
	MergedCommand(Id, Merged);
	const bool bOk = IRammsControlSink::Execute_SetAxis(Sink, Id, Merged.Value, Merged.Source);
	if (bOk)
	{
		HeldAxes.Add(Id, Merged.Source);
	}
	else
	{
		Slot.Commanded.Remove(Id);
	}
	if (bLogCommands)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[ControlInput] %s = %.3f (this binding %.3f) -> %s"), *Id.ToString(), Merged.Value, Value, bOk ? TEXT("ok") : TEXT("refused"));
	}
	return bOk;
}

void URammsControlInputComponent::LetGo(FSlot& Slot, FName Id)
{
	Slot.Commanded.Remove(Id);
	// Another binding holding it drives it on, at its own value.
	FCommand Merged;
	if (MergedCommand(Id, Merged))
	{
		if (Sink && IRammsControlSink::Execute_SetAxis(Sink, Id, Merged.Value, Merged.Source))
		{
			HeldAxes.Add(Id, Merged.Source);
		}
		return;
	}
	// As the source that holds it; one this component never set, as its own.
	const ERammsControlSource* HeldAs = HeldAxes.Find(Id);
	if (Sink)
	{
		IRammsControlSink::Execute_ReleaseAxis(Sink, Id, HeldAs ? *HeldAs : Source);
	}
	HeldAxes.Remove(Id);
	if (bLogCommands)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[ControlInput] release %s"), *Id.ToString());
	}
}

void URammsControlInputComponent::TryBind()
{
	APawn*			   Pawn = Cast<APawn>(GetOwner());
	APlayerController* PC = Pawn ? Cast<APlayerController>(Pawn->GetController()) : nullptr;
	if (!PC || !PC->IsLocalController())
	{
		if (BoundInputComponent.IsValid() || BoundPC.IsValid())
		{
			Unbind();
		}
		return;
	}
	UEnhancedInputComponent* EIC = Cast<UEnhancedInputComponent>(Pawn->InputComponent.Get());
	if (!EIC)
	{
		return;
	}
	if (BoundInputComponent.Get() == EIC && BoundPC.Get() == PC)
	{
		return;
	}
	Unbind();

	if (!ResolveSink())
	{
		return; // no surface on this pawn (yet)
	}
	ResolveSlots();

	ULocalPlayer* LP = PC->GetLocalPlayer();
	BoundSubsystem = LP ? ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(LP) : nullptr;
	if (BoundSubsystem.IsValid())
	{
		for (const URammsControlInputMap* Map : InputMaps)
		{
			if (Map && Map->MappingContext && !BoundSubsystem->HasMappingContext(Map->MappingContext))
			{
				BoundSubsystem->AddMappingContext(Map->MappingContext, Map->Priority);
				AddedContexts.Add(Map->MappingContext);
			}
		}
	}

	for (int32 s = 0; s < Slots.Num(); ++s)
	{
		const URammsControlInputMap* Map = Slots[s].Map.Get();
		if (!Map || !Map->Bindings.IsValidIndex(Slots[s].Index))
		{
			continue;
		}
		const FRammsControlInputBinding& B = Map->Bindings[Slots[s].Index];
		if (!B.Action)
		{
			continue;
		}
		switch (B.Mode)
		{
			case ERammsControlInputMode::Action:
				// Fired on the first Triggered of a press (OnTriggered), not on
				// Started, so that a Hold trigger on the mapping holds it back.
				// Started notes the device, for a trigger that fires on release.
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Started, [this, s](const FInputActionInstance& I) { OnStarted(s, I); }).GetHandle());
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Triggered, [this, s](const FInputActionInstance& I) { OnTriggered(s, I); }).GetHandle());
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Completed, [this, s](const FInputActionInstance& I) { OnCompleted(s, I); }).GetHandle());
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Canceled, [this, s](const FInputActionInstance& I) { OnCompleted(s, I); }).GetHandle());
				break;
			case ERammsControlInputMode::IncrementRate:
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Started, [this, s](const FInputActionInstance& I) { OnStarted(s, I); }).GetHandle());
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Triggered, [this, s](const FInputActionInstance& I) { OnTriggered(s, I); }).GetHandle());
				break;
			case ERammsControlInputMode::Axis:
			case ERammsControlInputMode::Stick:
			default:
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Triggered, [this, s](const FInputActionInstance& I) { OnTriggered(s, I); }).GetHandle());
				BindingHandles.Add(EIC->BindActionInstanceLambda(B.Action, ETriggerEvent::Completed, [this, s](const FInputActionInstance& I) { OnCompleted(s, I); }).GetHandle());
				break;
		}
	}

	BoundInputComponent = EIC;
	BoundPC = PC;
	if (bLogCommands)
	{
		UE_LOG(LogTemp, Log, TEXT("[ControlInput] '%s' bound %d action bindings for %s"), *GetOwner()->GetName(), BindingHandles.Num(), *PC->GetName());
	}
}

void URammsControlInputComponent::Unbind()
{
	if (UEnhancedInputComponent* EIC = BoundInputComponent.Get())
	{
		for (uint32 Handle : BindingHandles)
		{
			EIC->RemoveBindingByHandle(Handle);
		}
	}
	BindingHandles.Reset();
	if (UEnhancedInputLocalPlayerSubsystem* Subsystem = BoundSubsystem.Get())
	{
		// Only the contexts this component added: one already present at bind
		// time belongs to someone else (a controller, another pawn component).
		for (const TWeakObjectPtr<const UInputMappingContext>& Context : AddedContexts)
		{
			if (const UInputMappingContext* IMC = Context.Get())
			{
				Subsystem->RemoveMappingContext(IMC);
			}
		}
	}
	AddedContexts.Reset();
	// Let go of everything this driver was holding.
	if (Sink)
	{
		for (const TPair<FName, ERammsControlSource>& Held : HeldAxes)
		{
			IRammsControlSink::Execute_ReleaseAxis(Sink, Held.Key, Held.Value);
		}
	}
	HeldAxes.Reset();
	for (FSlot& Slot : Slots)
	{
		Slot.bHeld = Slot.bFired = false;
		Slot.bAwaitCentre[0] = Slot.bAwaitCentre[1] = Slot.bAwaitCentre[2] = false;
		Slot.Commanded.Reset();
		Slot.PressSource = Source;
	}
	IncrementTargets.Reset();
	Injections.Reset();
	BoundInputComponent = nullptr;
	BoundPC = nullptr;
	BoundSubsystem = nullptr;
}

void URammsControlInputComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	TryBind();
	if (!BoundInputComponent.IsValid())
	{
		return;
	}
	ResolveSlots(); // picks up surface rebuilds (new contributors, registry loads)
	for (FSlot& Slot : Slots)
	{
		TakeCentreRequests(Slot);
	}

	// Held injections: re-feed each action every tick until it expires.
	if (Injections.Num() > 0)
	{
		const double Now = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
		if (UEnhancedInputLocalPlayerSubsystem* Subsystem = BoundSubsystem.Get())
		{
			for (const FInjection& Inj : Injections)
			{
				if (const UInputAction* Action = Inj.Action.Get())
				{
					Subsystem->InjectInputForAction(Action, FInputActionValue(Inj.Value), {}, {});
				}
			}
		}
		Injections.RemoveAll([Now](const FInjection& Inj) { return !Inj.Action.IsValid() || Now >= Inj.Until; });
	}
}

void URammsControlInputComponent::InjectAction(const UInputAction* Action, FVector Value, float HoldSeconds)
{
	if (!Action)
	{
		return;
	}
	const double Now = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
	FInjection*	 Existing = Injections.FindByPredicate([Action](const FInjection& I) { return I.Action.Get() == Action; });
	FInjection&	 Inj = Existing ? *Existing : Injections.AddDefaulted_GetRef();
	Inj.Action = Action;
	Inj.Value = Value;
	Inj.Until = Now + FMath::Max(0.0f, HoldSeconds);
	// Inject right away as well, so a one-shot lands this frame if we're
	// called before input processing.
	if (UEnhancedInputLocalPlayerSubsystem* Subsystem = BoundSubsystem.Get())
	{
		Subsystem->InjectInputForAction(Action, FInputActionValue(Value), {}, {});
	}
}

bool URammsControlInputComponent::InjectActionByName(FName ActionName, FVector Value, float HoldSeconds)
{
	for (const URammsControlInputMap* Map : InputMaps)
	{
		if (!Map)
		{
			continue;
		}
		for (const FRammsControlInputBinding& B : Map->Bindings)
		{
			if (B.Action && B.Action->GetFName() == ActionName)
			{
				InjectAction(B.Action, Value, HoldSeconds);
				return true;
			}
		}
	}
	return false;
}

TArray<FName> URammsControlInputComponent::GetBoundActionNames() const
{
	TArray<FName> Out;
	if (!BoundInputComponent.IsValid())
	{
		return Out;
	}
	for (const FSlot& Slot : Slots)
	{
		const URammsControlInputMap* Map = Slot.Map.Get();
		if (Map && Map->Bindings.IsValidIndex(Slot.Index) && Map->Bindings[Slot.Index].Action)
		{
			Out.AddUnique(Map->Bindings[Slot.Index].Action->GetFName());
		}
	}
	return Out;
}

// --- action handlers -------------------------------------------------------------

void URammsControlInputComponent::OnStarted(int32 SlotIndex, const FInputActionInstance& Instance)
{
	if (!Sink || !Slots.IsValidIndex(SlotIndex))
	{
		return;
	}
	ResolveSlots(); // another callback this input frame may have changed the surface
	FSlot&						 Slot = Slots[SlotIndex];
	const URammsControlInputMap* Map = Slot.Map.Get();
	if (!Map || !Map->Bindings.IsValidIndex(Slot.Index))
	{
		return;
	}
	const FRammsControlInputBinding& B = Map->Bindings[Slot.Index];
	if (B.Mode == ERammsControlInputMode::Action)
	{
		ERammsControlSource Device = Source;
		Slot.PressSource = DeviceOf(Slot, Device) ? Device : Source;
		Slot.bPressedOnDevice = IsOnDevice(Slot);
	}
	else if (B.Mode == ERammsControlInputMode::IncrementRate)
	{
		// Start moving from wherever the control is now.
		for (int32 a = 0; a < 3; ++a)
		{
			for (const FName& Id : Slot.Ids[a])
			{
				IncrementTargets.Add(Id, IRammsControlSink::Execute_GetAxisValue(Sink, Id));
			}
		}
	}
}

void URammsControlInputComponent::OnTriggered(int32 SlotIndex, const FInputActionInstance& Instance)
{
	if (!Sink || !Slots.IsValidIndex(SlotIndex))
	{
		return;
	}
	ResolveSlots(); // another callback this input frame may have changed the surface
	FSlot&						 Slot = Slots[SlotIndex];
	const URammsControlInputMap* Map = Slot.Map.Get();
	if (!Map || !Map->Bindings.IsValidIndex(Slot.Index))
	{
		return;
	}
	const FRammsControlInputBinding& B = Map->Bindings[Slot.Index];
	const ERammsControlSource		 From = SourceOf(Slot);
	if (B.Mode == ERammsControlInputMode::Action)
	{
		// Once per press: Triggered repeats while a plain button is held.
		if (Slot.bFired)
		{
			return;
		}
		Slot.bFired = true;
		// A key of the player's pressed it: the robot's own controls (the entry only they reach, which a robot's
		// stops count as a person). Injected (InjectAction, Blueprint-callable): the reflected entry, as any call.
		const bool bAtControls = Slot.bPressedOnDevice || IsOnDevice(Slot);
		for (const FName& Id : Slot.Ids[0])
		{
			const bool bOk = bAtControls ? IRammsControlSink::TriggerAtControls(Sink, Id, From) : IRammsControlSink::Execute_TriggerAction(Sink, Id, From);
			if (bLogCommands)
			{
				UE_LOG(LogTemp, Log, TEXT("[ControlInput] trigger %s%s -> %s"), *Id.ToString(), bAtControls ? TEXT("") : TEXT(" (injected)"), bOk ? TEXT("ok") : TEXT("refused"));
			}
		}
		return;
	}
	const FVector Value = Instance.GetValue().Get<FVector>();
	const float	  Dt = GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.0f;
	// A centre asked of what it drives since it last looked (before it is
	// taken to be held now: a press that begins after the ask has nothing to
	// wait out).
	TakeCentreRequests(Slot);
	// Held until Completed, which IncrementRate is not bound to.
	Slot.bHeld = B.Mode != ERammsControlInputMode::IncrementRate;

	for (int32 a = 0; a < 3; ++a)
	{
		// Waiting for centre, it sends nothing at all -- not even a 0, which
		// would take the control from whoever drives it -- up to and including
		// the sample that ends the wait.
		const bool	bWaiting = Slot.bAwaitCentre[a];
		const float V = RammsControlInput::StepCentre(Slot.bAwaitCentre[a], Component(Value, a)) * B.Scale;
		if (bWaiting)
		{
			continue;
		}
		for (const FName& Id : Slot.Ids[a])
		{
			if (B.Mode == ERammsControlInputMode::IncrementRate)
			{
				float* Target = IncrementTargets.Find(Id);
				if (!Target)
				{
					Target = &IncrementTargets.Add(Id, IRammsControlSink::Execute_GetAxisValue(Sink, Id));
				}
				*Target += V * B.RatePerSecond * Dt;
				FRammsControlAxis Axis;
				if (SurfaceAxis(Id, Axis))
				{
					*Target = Axis.Clamp(*Target);
				}
				IRammsControlSink::Execute_SetAxis(Sink, Id, *Target, From);
				// A held Position target is not "held" in the spring-back sense:
				// letting go leaves the motor where it is.
			}
			else // Axis, Stick: merged with any other binding on the control
			{
				Command(Slot, Id, V, From);
			}
		}
	}
}

void URammsControlInputComponent::OnCompleted(int32 SlotIndex, const FInputActionInstance& Instance)
{
	if (!Sink || !Slots.IsValidIndex(SlotIndex))
	{
		return;
	}
	ResolveSlots(); // another callback this input frame may have changed the surface
	FSlot&						 Slot = Slots[SlotIndex];
	const URammsControlInputMap* Map = Slot.Map.Get();
	const bool					 bAction = Map && Map->Bindings.IsValidIndex(Slot.Index) && Map->Bindings[Slot.Index].Mode == ERammsControlInputMode::Action;
	Slot.bHeld = Slot.bFired = false;
	Slot.bAwaitCentre[0] = Slot.bAwaitCentre[1] = Slot.bAwaitCentre[2] = false;
	Slot.PressSource = Source;
	Slot.bPressedOnDevice = false;
	if (bAction)
	{
		return; // nothing held
	}
	// Only what this binding commanded: a control it was waiting to drive is
	// someone else's.
	TArray<FName> Held;
	Slot.Commanded.GetKeys(Held);
	for (const FName& Id : Held)
	{
		LetGo(Slot, Id);
	}
}

ERammsControlSource URammsControlInputComponent::SourceOf(const FSlot& Slot) const
{
	// The device driving it now, else the one that pressed it (a trigger that
	// fires on release finds its key already up), else Source.
	ERammsControlSource Device = Source;
	return DeviceOf(Slot, Device) ? Device : Slot.PressSource;
}

bool URammsControlInputComponent::DeviceOf(const FSlot& Slot, ERammsControlSource& OutSource) const
{
	// The keys mapped to the action say which device drives it: a keyboard key
	// down is Source's, else a gamepad key off rest is the gamepad's. Neither
	// (an injection: a touch panel, a test) is no answer. Only for the
	// player's own devices -- a component told to report another source
	// reports it.
	const APlayerController*				  PC = BoundPC.Get();
	const UEnhancedInputLocalPlayerSubsystem* Subsystem = BoundSubsystem.Get();
	const URammsControlInputMap*			  Map = Slot.Map.Get();
	OutSource = Source;
	if (Source != ERammsControlSource::Keyboard || !PC || !Subsystem || !Map || !Map->Bindings.IsValidIndex(Slot.Index))
	{
		return true;
	}
	bool bGamepad = false;
	for (const FKey& Key : Subsystem->QueryKeysMappedToAction(Map->Bindings[Slot.Index].Action))
	{
		if (!Key.IsGamepadKey())
		{
			if (!Key.IsAnalog() && PC->IsInputKeyDown(Key))
			{
				return true;
			}
		}
		else if (!bGamepad)
		{
			bGamepad = Key.IsAxis1D() ? PC->GetInputAnalogKeyState(Key) != 0.0f
				: Key.IsAnalog()	  ? !PC->GetInputVectorKeyState(Key).IsZero()
									  : PC->IsInputKeyDown(Key);
		}
	}
	if (bGamepad)
	{
		OutSource = ERammsControlSource::Gamepad;
	}
	return bGamepad;
}

bool URammsControlInputComponent::IsOnDevice(const FSlot& Slot) const
{
	const APlayerController*				  PC = BoundPC.Get();
	const UEnhancedInputLocalPlayerSubsystem* Subsystem = BoundSubsystem.Get();
	const URammsControlInputMap*			  Map = Slot.Map.Get();
	if (!PC || !Subsystem || !Map || !Map->Bindings.IsValidIndex(Slot.Index))
	{
		return false;
	}
	for (const FKey& Key : Subsystem->QueryKeysMappedToAction(Map->Bindings[Slot.Index].Action))
	{
		const bool bActive = Key.IsAxis1D() ? PC->GetInputAnalogKeyState(Key) != 0.0f
			: Key.IsAnalog()				? !PC->GetInputVectorKeyState(Key).IsZero()
											: PC->IsInputKeyDown(Key);
		if (bActive)
		{
			return true;
		}
	}
	return false;
}
