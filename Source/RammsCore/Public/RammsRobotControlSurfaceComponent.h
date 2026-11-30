// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Containers/Ticker.h"
#include "RammsControlTypes.h"
#include "RammsControlSurfaceProvider.h"
#include "RammsControlSink.h"
#include "RammsRobotStop.h"
#include "RammsRobotControlSurfaceComponent.generated.h"

class URammsRobotBaseComponent;
class IRammsControlContributor;

/**
 * The robot's control surface: one component per robot actor that
 *
 *  - gathers every IRammsControlContributor on the actor (differential
 *    drive, RAMMP Gen1 lift controller, 5-bar linkages, camera, arm...) and merges
 *    their descriptions into one FRammsControlSurface,
 *  - appends a raw "Motors" group for every RobotBase registry motor no
 *    contributor claims (type / range / units from FRammsMotorSpec), so a
 *    freshly imported robot with only a RobotBase is already controllable,
 *  - implements IRammsControlSurfaceProvider / IRammsControlSink: routes each
 *    command to the owning contributor (or straight to the RobotBase for a
 *    raw motor) and arbitrates between sources — an Autonomy or Remote
 *    command holds an axis over local input for ExternalHoldSeconds, the way
 *    the differential drive's external input does,
 *  - registers itself with URammsControlSurfaceRegistry (ramms-control) so
 *    generic panels and input components find every controllable robot in the
 *    world without this module depending on any of them.
 *
 * Nothing here is wired by name: add a contributor component to the actor and
 * its controls appear. The plain UFUNCTIONs (DescribeControlSurface,
 * SetControl...) mirror the interface for Python / Remote Control callers.
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API URammsRobotControlSurfaceComponent : public UActorComponent, public IRammsControlSurfaceProvider, public IRammsControlSink, public IRammsStopParticipant
{
	GENERATED_BODY()

public:
	URammsRobotControlSurfaceComponent();

	/** Shown by panels; empty = the owner's name. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface")
	FText RobotDisplayName;

	/** Expose registry motors no contributor claims as raw motor axes. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface")
	bool bExposeUnclaimedMotors = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface")
	FName UnclaimedMotorGroup = FName("Motors");

	/** Carry the robot's stops as the Safety group (safety.estop, safety.reset, safety.state, safety.status), on a
	 *  robot that has a robot base. Off: no stop control is published here (the robot base's stops are still
	 *  there for code and the console, and a stop still closes this surface). Not Blueprint-writable: authored
	 *  on the robot, not set from a remote property. */
	UPROPERTY(EditAnywhere, Category = "Control Surface|Safety")
	bool bExposeSafetyControls = true;

	/** ... and, with them, the simulated power loss (safety.power_loss, safety.power_restore): a simulator's
	 *  trigger, which a panel that draws every action as a button puts beside the emergency stop. Off: left
	 *  out (the robot base's calls and the console still have it). */
	UPROPERTY(EditAnywhere, Category = "Control Surface|Safety")
	bool bExposeSimulatedPowerLoss = true;

	/**
	 * Also gather contributors from actors held by this actor's
	 * UChildActorComponents.
	 *
	 * A child actor is how a robot is composed out of robots -- the RAMMP Gen1
	 * carries its arm that way -- and from the driver's side that arm is part
	 * of the machine, not a separate one. Gathering only from the owner left
	 * those controls with nowhere to be published: the arm simulated, carried
	 * a teleop contributor, and could not be commanded by anything.
	 *
	 * A child actor with a control surface **of its own** is skipped, along
	 * with everything below it. It publishes itself, and gathering it here too
	 * would put every one of its controls on two surfaces, where releasing on
	 * one would not release on the other.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface")
	bool bGatherFromChildActors = true;

	/**
	 * How far to follow child actors. 1 is the arm on the base; deeper is an
	 * arm carrying its own tool.
	 *
	 * Bounded because the walk is over spawned actors rather than a static
	 * tree, and an actor that reaches itself through a chain of child actors
	 * would otherwise be gathered until the stack ran out. Visited actors are
	 * tracked as well, so this is a second line rather than the only one.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface", meta = (ClampMin = "0", ClampMax = "8"))
	int32 ChildActorGatherDepth = 2;

	/** The depth the walk will actually honour, whatever it was handed.
	 *
	 *  `ClampMax` above constrains a details panel and nothing else: the field
	 *  is BlueprintReadWrite and serialized, so Blueprint, C++ or an older
	 *  asset can carry any value at all. Since the recursion tests against it,
	 *  an out-of-range one would quietly remove the bound rather than be
	 *  rejected, so the walk clamps rather than trusts. */
	static constexpr int32 MaxChildActorGatherDepth = 8;

	/** How long a Remote / Autonomy command holds a control over local input
	 *  (equal or lower priority yields at once). Clamped to [MinHoldSeconds,
	 *  MaxHoldSeconds] where it is used, whatever it is set to: it is
	 *  Blueprint-writable, so reachable from a Blueprint graph or Remote
	 *  Control's property route, and ClampMin reaches only the details panel.
	 *  The drive deadman has its own window (DeadmanSeconds). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Control Surface", meta = (ClampMin = "0.1", ClampMax = "2.0"))
	float ExternalHoldSeconds = 0.3f;

	/**
	 * The drive deadman's window: how long a Continuous or Velocity control a
	 * Remote / Autonomy source holds lasts once nothing more is heard from
	 * that source (see ExpireQuietHolds), before a grace of the last
	 * DeadmanGraceFrames frames. Clamped to [MinHoldSeconds, MaxHoldSeconds]
	 * where it is used.
	 *
	 * Class defaults only, and not Blueprint-visible: a safety window is set
	 * on the robot, not changed at run time -- in particular not by a Remote
	 * Control client, whose property route can write any Blueprint-writable or
	 * instance-editable property. (Public in C++ for tests.)
	 */
	UPROPERTY(EditDefaultsOnly, Category = "Control Surface", meta = (ClampMin = "0.1", ClampMax = "2.0"))
	float DeadmanSeconds = 0.3f;

	/** The range ExternalHoldSeconds and DeadmanSeconds are clamped to where used. */
	static constexpr float MinHoldSeconds = 0.1f;
	static constexpr float MaxHoldSeconds = 2.0f;

	/** ExternalHoldSeconds as arbitration uses it. */
	float GetExternalHoldSecondsClamped() const;
	/** DeadmanSeconds as the deadman uses it. */
	float GetDeadmanSecondsClamped() const;

	/**
	 * The surface that governs Component: the one on its own actor, or failing
	 * that the one on the actor carrying it as a child actor, and so on up.
	 *
	 * A contributor could assume its surface sat beside it, which stopped being
	 * true the moment surfaces began gathering from carried actors. Something
	 * on a child actor now publishes into its PARENT's surface while looking
	 * for its own on an actor that has none -- so a drive-mode switch would
	 * change which controls a contributor describes without rebuilding the
	 * surface those controls actually live on, and its stance commands would
	 * find no surface to go through. Asking this rather than GetOwner keeps
	 * both halves talking about the same surface.
	 */
	UFUNCTION(BlueprintPure, Category = "Control Surface")
	static URammsRobotControlSurfaceComponent* FindGoverningSurface(const UActorComponent* Component);

	/** Re-gather contributors and registry motors (also done on BeginPlay, on
	 *  the next tick, and when the RobotBase loads its table). */
	UFUNCTION(BlueprintCallable, Category = "Control Surface")
	void RebuildControlSurface();

	// --- Plain-function twins of the interfaces (Python / Remote Control) -----

	UFUNCTION(BlueprintPure, Category = "Control Surface")
	FRammsControlSurface DescribeControlSurface() const;

	UFUNCTION(BlueprintCallable, Category = "Control Surface")
	bool SetControl(FName Id, float Value, ERammsControlSource Source = ERammsControlSource::Script);

	/** Fire an Action control (or step an Enum), as Source. Source is the caller's word: a keyboard, gamepad or touch
	 *  source named here is not taken for a person at the robot's own controls by the robot's stops (it may set
	 *  one; it may not undo a person's). The robot's own controls use TriggerActionAtControls. */
	UFUNCTION(BlueprintCallable, Category = "Control Surface")
	bool TriggerControl(FName Id, ERammsControlSource Source = ERammsControlSource::Script);

	UFUNCTION(BlueprintCallable, Category = "Control Surface")
	bool ReleaseControl(FName Id, ERammsControlSource Source = ERammsControlSource::Script);

	UFUNCTION(BlueprintPure, Category = "Control Surface")
	float GetControlValue(FName Id) const;

	/** The control's current commanded target — what a panel shows on a slider,
	 *  as opposed to the live readback of GetControlValue.
	 *
	 *  For a Position / Velocity control routed to a contributor, the
	 *  contributor is authoritative: it reports the target it is actually
	 *  holding, including one set by a direct call on the controller
	 *  (SetAngularMotorTarget, SetEndpointTarget, SetJointAngles...) that
	 *  never passed through this surface — and false once it has released or
	 *  disabled that control, whatever was last commanded here.
	 *
	 *  Otherwise (raw registry motors, rate axes, contributors that don't
	 *  track targets) it is the last value this surface applied, from any
	 *  source.
	 *
	 *  False means no target: nothing commanded yet, or released. */
	UFUNCTION(BlueprintPure, Category = "Control Surface")
	bool GetControlTarget(FName Id, float& OutTarget) const;

	/** What a Text control reports now (a status line); empty when it reports
	 *  nothing or is not a Text control. */
	UFUNCTION(BlueprintPure, Category = "Control Surface")
	FString GetControlText(FName Id) const;

	/** The surface as JSON (FJsonObjectConverter), for Remote Control clients. */
	UFUNCTION(BlueprintCallable, Category = "Control Surface")
	FString GetControlSurfaceJson() const;

	/** The components currently contributing controls.
	 *
	 *  For callers that need tick ordering against whatever drives the robot
	 *  without naming controller classes: an input source ticks before these
	 *  so its command lands in the same frame. Returns components, not the
	 *  interface, because that is what AddTickPrerequisiteComponent takes. */
	UFUNCTION(BlueprintPure, Category = "Control Surface")
	TArray<UActorComponent*> GetContributorComponents() const;

	/** Every control surface registered in the world
	 *  (URammsControlSurfaceRegistry), for callers without subsystem access
	 *  such as Python. */
	UFUNCTION(BlueprintPure, Category = "Control Surface", meta = (WorldContext = "WorldContextObject"))
	static TArray<UObject*> FindControlSurfaces(const UObject* WorldContextObject);

	/** Have every input binding (URammsControlInputComponent: a stick, or an
	 *  axis key) that is held while it drives Id send it nothing more until it
	 *  has been back to centre -- the wait a held stick makes when what it
	 *  drives changes, asked for where what it drives has not changed but a
	 *  command held for one owner must not reach the next: a curb crossing
	 *  handing the robot back with the stick held back of centre. A binding not
	 *  held then is not affected. Sources that set Id themselves (panels,
	 *  scripts) are not held to it. */
	void RequireCentre(FName Id);
	/** How many times RequireCentre has been asked for Id (0 never): a binding
	 *  that saw fewer while held waits for centre. */
	int32 GetCentreRequests(FName Id) const;

	// --- the robot's stops (RammsRobotStop.h) -------------------------------------
	//
	// A robot with a robot base carries the Safety group: safety.estop,
	// safety.reset, safety.power_loss, safety.power_restore (actions) and
	// safety.state, safety.status (to read). While a stop is latched every
	// other control is refused, unless its contributor allows it
	// (IRammsControlContributor::AllowsControlWhileStopped).

	/** No Continuous or Velocity control has been commanded off its centre (and refused, a stop being latched)
	 *  for Seconds of this surface's clock, nor in the last three frames. OutWhich: the control and its source
	 *  ("drive.forward (Gamepad)"). What a reset of the emergency stop waits for: a stick let go just stops
	 *  asking. */
	bool AreMotionInputsQuiet(double Seconds, FString* OutWhich = nullptr) const;

	// IRammsStopParticipant: first of all (the commands in hand go before the controllers end what they do).
	virtual void  OnRobotStopped(ERammsStopCause Cause) override;
	virtual void  OnRobotPowerRestored() override;
	virtual void  OnRobotStopCleared() override;
	virtual int32 GetStopOrder() const override { return -100; }

	// --- the drive deadman ------------------------------------------------------

	/** The sources whose motion commands last only while they are heard from:
	 *  Remote and Autonomy, the ones that drive from outside the robot. */
	static bool IsDeadmanSource(ERammsControlSource Source);

	/** The kinds of control the deadman watches: Continuous and Velocity, the
	 *  ones that keep the robot moving for as long as they stand. Position,
	 *  Enum, Action and Text controls stand until changed. */
	static bool IsDeadmanKind(ERammsControlKind Kind);

	/** The deadman's grace is the length of the last this-many frames. */
	static constexpr int32 DeadmanGraceFrames = 2;

	/** The deadman reports at Log at most this often per surface; what it has
	 *  to say in between goes to Verbose. */
	static constexpr double DeadmanLogRepeatSeconds = 5.0;

	/**
	 * The drive deadman, once.
	 *
	 * A Continuous or Velocity control a Remote or Autonomy source holds
	 * springs back once nothing has been heard from that source on this
	 * surface for DeadmanSeconds + Grace before Now. Heard is per source, not
	 * per control: any command from it that this surface applies (a set, a
	 * trigger, a release, of any control) is the client still being there --
	 * the signal RammsAccess's packet watchdog uses -- so a client that sends
	 * its controls one request at a time is not taken for gone between them,
	 * and a control it set once stays while it keeps sending others. Remote
	 * Control carries no client identity, and Source is whatever the caller
	 * passes: two clients sending as the same source keep each other's
	 * commands alive.
	 *
	 * Springing back:
	 *  - a Continuous control goes back as a ReleaseControl from that source
	 *    would: through its contributor's ReleaseControl, or
	 *    ApplyControl(DefaultValue) where it cannot let go; a raw motor is
	 *    commanded its DefaultValue;
	 *  - a Velocity control is commanded its DefaultValue (0: stop), through
	 *    its contributor's ApplyControl or the raw motor's command, rather
	 *    than released: a released speed servo may coast, or keep its last
	 *    command (a MuJoCo <velocity> actuator cannot let go).
	 * Either way the hold goes, so local input takes over at once. A command
	 * latched behind the control (a drive's external input) goes back with
	 * it, and a client that dropped off the network stops the robot instead
	 * of leaving it on its last command.
	 *
	 * Not touched: Keyboard, Gamepad, Touch and Script commands; the robot's
	 * own (SetControlInternal); Position, Enum, Action and Text controls; a
	 * control another source has taken over since; one a rebuild of the
	 * surface dropped because it changed hands (the contributor that stood
	 * down let go of it: drive modes zero their commands when they do).
	 *
	 * Now is on the clock the holds are timed on (FPlatformTime::Seconds, as
	 * MayDrive's arbitration is, unless a test set its own): real time, which
	 * is what a client re-sending at 10 Hz keeps to, however the world is
	 * paused or dilated. Grace is what the ticker adds for the frame rate: the
	 * length of the last DeadmanGraceFrames frames, so a long frame (an editor
	 * throttled in the background, a hitch) is not taken for silence.
	 *
	 * Runs on the core ticker, once a frame, only while such a control is
	 * held. Public so a test can step it on its own clock. Returns how many
	 * controls sprang back.
	 */
	int32 ExpireQuietHolds(double Now, double Grace = 0.0);

	/** How many controls the deadman is watching now. */
	int32 GetDeadmanWatchCount() const { return DeadmanWatch.Num(); }

	/** Whether the deadman's core-ticker entry is registered (only while it
	 *  watches something). */
	bool IsDeadmanTickerActive() const { return DeadmanTicker.IsValid(); }

	/**
	 * What the deadman's core-ticker entry does each frame, for the surface
	 * WeakSurface refers to: nothing, and false (the entry goes), once that
	 * surface is gone; else ExpireQuietHolds at the surface's clock with the
	 * grace of its last DeadmanGraceFrames frames, and false -- the entry
	 * removed -- once nothing is left to watch. Public so a test can run it
	 * without ticking the core ticker.
	 */
	static bool StepDeadmanTicker(const TWeakObjectPtr<URammsRobotControlSurfaceComponent>& WeakSurface);

	// --- the robot's own commands, and commands carried over ----------------

	/**
	 * SetControl for the robot's own controllers (the stance a drive mode
	 * takes, a curb crossing holding the arm still): arbitrated and held
	 * exactly like SetControl, but not a client's command. It is not heard as
	 * its source being there, and the deadman does not watch it, so a
	 * controller sending as Autonomy keeps no Autonomy client's commands
	 * alive, and its own hold simply lapses. C++ only: nothing remote
	 * reaches it.
	 */
	bool SetControlInternal(FName Id, float Value, ERammsControlSource Source);

	/** TriggerControl for the robot's own controllers: not heard as its source
	 *  being there (see SetControlInternal). */
	bool TriggerControlInternal(FName Id, ERammsControlSource Source);

	/** When Id was last commanded by its holder, on this surface's clock; false
	 *  when nobody holds it. */
	bool GetHoldTime(FName Id, double& OutTime) const;

	/**
	 * Apply a command something already held, as of HoldTime: a drive-mode
	 * switch carrying the operator's drive commands into the incoming mode.
	 * Arbitrated and applied as SetControl is, but held from HoldTime rather
	 * than now, and not heard as its source being there: a client that went
	 * quiet before the switch gets no fresh lease from it, and the deadman
	 * springs its command back on the schedule it was on.
	 */
	bool ReapplyHeldControl(FName Id, float Value, ERammsControlSource Source, double HoldTime);

	/** Run arbitration and the deadman on Clock instead of
	 *  FPlatformTime::Seconds (unbound: real time again). Tests only. */
	void SetClockForTesting(TFunction<double()> Clock);

	// --- IRammsControlSurfaceProvider ---------------------------------------
	virtual FRammsControlSurface GetControlSurface_Implementation() const override;
	virtual int32				 GetControlSurfaceVersion_Implementation() const override;

	// --- IRammsControlSink ----------------------------------------------------
	virtual bool				SetAxis_Implementation(FName Id, float Value, ERammsControlSource Source) override;
	virtual bool				TriggerAction_Implementation(FName Id, ERammsControlSource Source) override;
	virtual bool				ReleaseAxis_Implementation(FName Id, ERammsControlSource Source) override;
	virtual float				GetAxisValue_Implementation(FName Id) const override;
	virtual ERammsControlSource GetAxisOwner_Implementation(FName Id) const override;
	/** See GetControlTarget for the precedence rules this implements. */
	virtual bool GetAxisTarget_Implementation(FName Id, float& OutTarget) const override;
	virtual bool GetAxisText_Implementation(FName Id, FText& OutText) const override;

	/**
	 * An action pressed at the robot's own controls by Device (IRammsControlSink::TriggerAtControls): a key or a
	 * gamepad button through URammsControlInputComponent, a button of the HUD drawn in this process. C++ only: no
	 * Blueprint, Remote Control call, Python or remote tool reaches it. For the robot's stops only this entry counts a
	 * keyboard, gamepad or touch source as a person: a stop set here by one is a person's, and a person's stop is
	 * undone (safety.reset, safety.power_restore) only here, or by the console's developer override. Through
	 * TriggerControl / TriggerAction, which take whatever source their caller names, a person's source is asked as a
	 * script for the stops (setting one is never refused). Anything else it does as TriggerAction does.
	 */
	virtual bool TriggerActionAtControls(FName Id, ERammsControlSource Device) override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	/** Where a control routes: a contributor, or a raw RobotBase motor. */
	struct FRoute
	{
		TWeakObjectPtr<UObject> Contributor; // implements IRammsControlContributor
		FName					MotorId;	 // raw motor when Contributor is null
		bool					bSafety = false; // the surface's own Safety group: the robot base's stops
	};

	/** A stop is latched and Id is not one of the controls that may be used meanwhile. (The robot base that
	 *  governs this surface's actor: its own, else the one of the actor that carries it.) */
	bool IsRefusedByStop(FName Id) const;
	/** Whether a source is a person at the robot's own controls (keyboard, gamepad, touch). */
	static bool IsPerson(ERammsControlSource Source);
	/** One of the Safety group's actions. A stop set through it by a person is a person's to undo: the robot base
	 *  keeps who set it (URammsRobotBaseComponent::TriggerEmergencyStopBy, ResetEmergencyStopBy). A person only
	 *  bAtControls (TriggerActionAtControls): otherwise a person's source is asked as a script. */
	bool TriggerSafety(FName Id, ERammsControlSource Source, bool bAtControls);
	/** The last off-centre motion command a latched stop refused (AreMotionInputsQuiet). */
	struct FRefusedMotion
	{
		bool				bAny = false;
		FName				Id;
		ERammsControlSource Source = ERammsControlSource::Script;
		double				Time = 0.0;
		uint64				Frame = 0;
	};
	FRefusedMotion RefusedMotion;

	/** Who last drove a control and when (for source arbitration). */
	struct FHold
	{
		ERammsControlSource Source = ERammsControlSource::Script;
		double				Time = 0.0;
	};

	/** Who a command comes from, for the deadman: a client (heard, and watched
	 *  where its kind and source are the deadman's), the robot itself (neither),
	 *  or a held command carried over as of its own time (watched, not heard). */
	enum class ECommandOrigin : uint8
	{
		Client,
		Robot,
		Carried,
	};

	UFUNCTION()
	void OnRegistryLoaded(URammsRobotBaseComponent* InBase);

	static int32			  Priority(ERammsControlSource Source);
	bool					  MayDrive(FName Id, ERammsControlSource Source) const;
	void					  Hold(FName Id, ERammsControlSource Source, double Time);
	IRammsControlContributor* ContributorFor(FName Id) const;
	void					  EnsureBuilt() const;
	/** The clock holds and the deadman run on (FPlatformTime, unless a test set one). */
	double ClockNow() const;

	/** SetAxis, for Origin. HoldTime: when the hold starts (Carried only). */
	bool ApplyAxis(FName Id, float Value, ERammsControlSource Source, ECommandOrigin Origin, double HoldTime);
	/** TriggerAction without the hearing. bAtControls: pressed at the robot's own controls (TriggerActionAtControls). */
	bool TriggerAxis(FName Id, ERammsControlSource Source, bool bAtControls = false);
	/** ReleaseAxis without the hearing: what the deadman lets go through. */
	bool ReleaseHeld(FName Id, ERammsControlSource Source);
	/** Command a held Velocity control its DefaultValue and drop the hold. */
	bool StopHeldVelocity(FName Id);

	UPROPERTY(Transient)
	TObjectPtr<URammsRobotBaseComponent> Base;

	mutable FRammsControlSurface Surface;
	mutable TMap<FName, FRoute>	 Routes;
	mutable TMap<FName, FHold>	 Holds;
	/** Last value commanded per control (any source); cleared when a Position / Velocity axis is released. */
	TMap<FName, float> Targets;
	/** RequireCentre's asks, per control. */
	TMap<FName, int32> CentreRequests;

	/** Continuous / Velocity controls a deadman source holds: ExpireQuietHolds' list. */
	TSet<FName> DeadmanWatch;
	/** When each deadman source was last heard from on this surface (ClockNow;
	 *  0: never). */
	double HeardRemote = 0.0;
	double HeardAutonomy = 0.0;
	/** The core-ticker entry that runs ExpireQuietHolds while DeadmanWatch has
	 *  anything; invalid when idle. */
	FTSTicker::FDelegateHandle DeadmanTicker;
	/** ClockNow when the ticker last ran ExpireQuietHolds (until its first run:
	 *  when it was started). */
	double LastDeadmanCheck = 0.0;
	/** The frame before that one's length (0 until it has run twice). */
	double PreviousDeadmanGap = 0.0;
	/** ClockNow when the deadman last reported at Log (< 0: never). */
	double LastDeadmanReport = -1.0;
	/** A test's clock (unbound: FPlatformTime::Seconds). */
	TFunction<double()> ClockOverride;
	/** Source was heard from now (a no-op for any but a deadman source). */
	void NoteHeard(ERammsControlSource Source);
	/** When Source was last heard from (0: never). */
	double LastHeard(ERammsControlSource Source) const;
	/** After a command was applied: watch Id if it is Source's and lapses,
	 *  forget it otherwise. */
	void UpdateDeadman(FName Id, ERammsControlKind Kind, ERammsControlSource Source, ECommandOrigin Origin);
	void StartDeadmanTicker();
	void StopDeadmanTicker();
	/** One frame of the ticker at Now: the grace from the frame lengths, then
	 *  ExpireQuietHolds. True while there is anything left to watch. */
	bool TickDeadman(double Now);
	/** Append Actor's contributor-bearing components, then those of its child
	 *  actors, depth-first and bounded. */
	void GatherContributorComponents(AActor* Actor, int32 Depth, TSet<AActor*>& Visited,
		TArray<UActorComponent*>& OutComponents) const;

	mutable int32 Version = 0;
	mutable bool  bBuilt = false;
};
