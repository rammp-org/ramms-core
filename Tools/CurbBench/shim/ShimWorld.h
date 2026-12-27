// Components, actors and the world they tick in.
#pragma once
#include "CoreMinimal.h"
#include "HAL/IConsoleManager.h"
#include "Math/Transform.h"

enum ELevelTick
{
	LEVELTICK_TimeOnly = 0,
	LEVELTICK_ViewportsOnly = 1,
	LEVELTICK_All = 2,
	LEVELTICK_PauseTick = 3
};
enum ETickingGroup : int
{
	TG_PrePhysics = 0,
	TG_StartPhysics,
	TG_DuringPhysics,
	TG_EndPhysics,
	TG_PostPhysics,
	TG_PostUpdateWork,
	TG_LastDemotable
};
namespace EEndPlayReason
{
	enum Type : int
	{
		Destroyed,
		LevelTransition,
		EndPlayInEditor,
		RemovedFromWorld,
		Quit
	};
} // namespace EEndPlayReason
namespace EComponentCreationMethod
{
}
struct FTickFunction
{
	bool					   bCanEverTick = false;
	bool					   bStartWithTickEnabled = true;
	bool					   bTickEvenWhenPaused = false;
	bool					   bAllowTickOnDedicatedServer = true;
	bool					   bRunOnAnyThread = false;
	bool					   bEnabled = true;
	bool					   bHighPriority = false;
	TEnumAsByte<ETickingGroup> TickGroup = TG_PrePhysics;
	TEnumAsByte<ETickingGroup> EndTickGroup = TG_PrePhysics;
	std::vector<UObject*>	   After;
	void					   SetTickFunctionEnable(bool b) { bEnabled = b; }
	bool					   IsTickFunctionEnabled() const { return bEnabled; }
	void					   SetPriorityIncludingPrerequisites(bool) {}
	void					   RegisterTickFunction(void*) {}
	bool					   IsTickFunctionRegistered() const { return true; }
	TEnumAsByte<ETickingGroup> GetActualTickGroup() const { return TickGroup; }
	void					   AddPrerequisite(UObject* O, FTickFunction&) { After.push_back(O); }
	void					   RemovePrerequisite(UObject* O, FTickFunction&) { After.erase(std::remove(After.begin(), After.end(), O), After.end()); }
};
struct FActorComponentTickFunction : FTickFunction
{
};
struct FActorTickFunction : FTickFunction
{
};

class UActorComponent : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("ActorComponent", UObject::StaticClass(), &ShimConstruct<UActorComponent>);
		return &C;
	}
	UClass*		 GetClass() const override { return StaticClass(); }
	virtual void OnRegister() {}
	virtual void OnUnregister() {}
	virtual void InitializeComponent() {}
	virtual void BeginPlay() { bBegun = true; }
	virtual void EndPlay(const EEndPlayReason::Type) { bBegun = false; }
	virtual void TickComponent(float, ELevelTick, FActorComponentTickFunction*) {}
	virtual void SetComponentTickEnabled(bool b) { PrimaryComponentTick.bEnabled = b; }
	bool		 IsComponentTickEnabled() const { return PrimaryComponentTick.bEnabled; }
	void		 SetTickGroup(ETickingGroup G) { PrimaryComponentTick.TickGroup = G; }
	void		 SetComponentTickInterval(float S)
	{
		SHIM_CHECK(S <= 0.0f); // every tick comes every frame here (a slower one is not made out to be as fast)
	}
	void AddTickPrerequisiteComponent(UActorComponent* C) { PrimaryComponentTick.After.push_back(C); }
	void RemoveTickPrerequisiteComponent(UActorComponent* C)
	{
		auto& A = PrimaryComponentTick.After;
		A.erase(std::remove(A.begin(), A.end(), C), A.end());
	}
	void	AddTickPrerequisiteActor(AActor*) { SHIM_CHECK(!"an actor's own tick, which there is not here"); }
	AActor* GetOwner() const { return Owner; }
	template <typename T>
	T*							GetOwner() const;
	UWorld*						GetWorld() const override;
	bool						HasBegunPlay() const { return bBegun; }
	void*						GetComponentLevel() const { return nullptr; }
	bool						IsRegistered() const { return Owner != nullptr; }
	bool						IsActive() const { return true; }
	virtual void				Activate(bool = false) {}
	virtual void				Deactivate() {}
	void						RegisterComponent() {}
	void						UnregisterComponent() {}
	virtual void				DestroyComponent(bool = false) {}
	bool						IsBeingDestroyed() const { return false; }
	bool						ComponentHasTag(FName T) const { return ComponentTags.Contains(T); }
	void						MarkRenderStateDirty() {}
	FActorComponentTickFunction PrimaryComponentTick;
	TArray<FName>				ComponentTags;
	bool						bWantsInitializeComponent = false;
	bool						bAutoActivate = false;
	bool						bAutoRegister = true;
	bool						bTickInEditor = false;
	AActor*						Owner = nullptr;
	bool						bBegun = false;
};

class USceneComponent : public UActorComponent
{
public:
	static UClass* StaticClass()
	{
		static UClass C("SceneComponent", UActorComponent::StaticClass(), &ShimConstruct<USceneComponent>);
		return &C;
	}
	UClass*			   GetClass() const override { return StaticClass(); }
	virtual FTransform GetComponentTransform() const { return World; }
	FVector			   GetComponentLocation() const { return GetComponentTransform().GetLocation(); }
	FQuat			   GetComponentQuat() const { return GetComponentTransform().GetRotation(); }
	FRotator		   GetComponentRotation() const { return GetComponentQuat().Rotator(); }
	FVector			   GetForwardVector() const { return GetComponentQuat().GetForwardVector(); }
	FVector			   GetRightVector() const { return GetComponentQuat().GetRightVector(); }
	FVector			   GetUpVector() const { return GetComponentQuat().GetUpVector(); }
	USceneComponent*   GetAttachParent() const { return Parent; }
	bool			   IsVisible() const { return true; }
	USceneComponent*   Parent = nullptr;
	FTransform		   World;
};
class UPrimitiveComponent : public USceneComponent
{
public:
	static UClass* StaticClass()
	{
		static UClass C("PrimitiveComponent", USceneComponent::StaticClass(), &ShimConstruct<UPrimitiveComponent>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
	bool	IsSimulatingPhysics(FName = NAME_None) const { return false; }
	FVector GetPhysicsLinearVelocity(FName = NAME_None) const { return FVector::ZeroVector; }
	FVector GetPhysicsAngularVelocityInRadians(FName = NAME_None) const { return FVector::ZeroVector; }
	FVector GetPhysicsAngularVelocityInDegrees(FName = NAME_None) const { return FVector::ZeroVector; }
};
/** A body of Unreal's own physics: here there are none, and what asks for one is given none. */
class UPhysicalMaterial
{
public:
	float Friction = 0.7f;
	float Restitution = 0.0f;
};
struct FBodyInstance
{
	bool	   IsValidBodyInstance() const { return false; }
	bool	   IsInstanceSimulatingPhysics() const { return false; }
	bool	   IsInstanceAwake() const { return false; }
	FTransform GetUnrealWorldTransform() const { return FTransform(); }
	FVector	   GetUnrealWorldAngularVelocityInRadians() const { return FVector::ZeroVector; }
	FVector	   GetUnrealWorldVelocity() const { return FVector::ZeroVector; }
	FVector	   GetUnrealWorldVelocityAtPoint(const FVector&) const { return FVector::ZeroVector; }
	FVector	   GetBodyInertiaTensor() const { return FVector::ZeroVector; }
	FVector	   GetCOMPosition() const { return FVector::ZeroVector; }
	FTransform GetMassSpaceToWorldSpace() const { return FTransform(); }
	float	   GetBodyMass() const { return 0.0f; }
	template <typename... A>
	void AddForce(A&&...)
	{
	}
	template <typename... A>
	void AddForceAtPosition(A&&...)
	{
	}
	template <typename... A>
	void AddTorqueInRadians(A&&...)
	{
	}
	template <typename... A>
	void SetAngularVelocityInRadians(A&&...)
	{
	}
	template <typename... A>
	void SetLinearVelocity(A&&...)
	{
	}
	template <typename... A>
	void SetMaxAngularVelocityInRadians(A&&...)
	{
	}
	void WakeInstance() {}
};
class USkeletalMeshComponent : public UPrimitiveComponent
{
public:
	FBodyInstance* GetBodyInstance(FName = NAME_None) const { return nullptr; }
	int32		   GetBoneIndex(FName) const { return INDEX_NONE; }
	FName		   GetParentBone(FName) const { return NAME_None; }
	FTransform	   GetSocketTransform(FName) const { return FTransform(); }
	FTransform	   GetBoneTransform(FName) const { return FTransform(); }
	FTransform	   GetBoneTransform(int32) const { return FTransform(); }
	FVector		   GetBoneLocation(FName) const { return FVector::ZeroVector; }
	static UClass* StaticClass()
	{
		static UClass C("SkeletalMeshComponent", UPrimitiveComponent::StaticClass(), &ShimConstruct<USkeletalMeshComponent>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
};
class UStaticMeshComponent : public UPrimitiveComponent
{
public:
	static UClass* StaticClass()
	{
		static UClass C("StaticMeshComponent", UPrimitiveComponent::StaticClass(), &ShimConstruct<UStaticMeshComponent>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
};
class UChildActorComponent : public USceneComponent
{
public:
	static UClass* StaticClass()
	{
		static UClass C("ChildActorComponent", USceneComponent::StaticClass(), &ShimConstruct<UChildActorComponent>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
	AActor* GetChildActor() const { return nullptr; }
};
class APlayerController;

class AActor : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("Actor", UObject::StaticClass(), &ShimConstruct<AActor>);
		return &C;
	}
	UClass*			   GetClass() const override { return StaticClass(); }
	UWorld*			   GetWorld() const override { return World; }
	virtual FTransform GetActorTransform() const { return Root ? Root->GetComponentTransform() : FTransform(); }
	FVector			   GetActorLocation() const { return GetActorTransform().GetLocation(); }
	FQuat			   GetActorQuat() const { return GetActorTransform().GetRotation(); }
	FRotator		   GetActorRotation() const { return GetActorQuat().Rotator(); }
	FVector			   GetActorForwardVector() const { return GetActorQuat().GetForwardVector(); }
	FVector			   GetActorRightVector() const { return GetActorQuat().GetRightVector(); }
	FVector			   GetActorUpVector() const { return GetActorQuat().GetUpVector(); }
	USceneComponent*   GetRootComponent() const { return Root; }
	void			   AddComponent(UActorComponent* C)
	{
		C->Owner = this;
		C->Outer = this;
		Owned.push_back(C);
	}
	template <typename T>
	T* FindComponentByClass() const
	{
		for (UActorComponent* C : Owned)
		{
			if (T* Hit = dynamic_cast<T*>(C))
			{
				return Hit;
			}
		}
		return nullptr;
	}
	UActorComponent* FindComponentByClass(const UClass* Class) const
	{
		for (UActorComponent* C : Owned)
		{
			if (C->IsA(Class))
			{
				return C;
			}
		}
		return nullptr;
	}
	template <typename T>
	T* GetComponentByClass() const
	{
		return FindComponentByClass<T>();
	}
	template <typename T, typename A>
	void GetComponents(TArray<T*, A>& Out, bool = false) const
	{
		Out.Reset();
		for (UActorComponent* C : Owned)
		{
			if (T* Hit = dynamic_cast<T*>(C))
			{
				Out.Add(Hit);
			}
		}
	}
	template <typename T, typename A>
	void GetComponents(TArray<TObjectPtr<T>, A>& Out, bool = false) const
	{
		Out.Reset();
		for (UActorComponent* C : Owned)
		{
			if (T* Hit = dynamic_cast<T*>(C))
			{
				Out.Add(Hit);
			}
		}
	}
	template <typename F>
	void ForEachComponent(bool, F&& Fn) const
	{
		for (UActorComponent* C : Owned)
		{
			Fn(C);
		}
	}
	std::vector<UActorComponent*> GetComponents() const { return Owned; }
	TArray<UActorComponent*>	  GetComponentsByClass(const UClass* K) const
	{
		TArray<UActorComponent*> Out;
		for (UActorComponent* C : Owned)
		{
			if (C->IsA(K))
			{
				Out.Add(C);
			}
		}
		return Out;
	}
	std::vector<UActorComponent*> GetComponentsByInterface(const UClass*) const { return Owned; }
	void						  GetAttachedActors(TArray<AActor*>& Out, bool = true, bool = false) const { Out.Reset(); }
	AActor*						  GetAttachParentActor() const { return nullptr; }
	AActor*						  GetParentActor() const { return nullptr; }
	UChildActorComponent*		  GetParentComponent() const { return nullptr; }
	AActor*						  GetOwner() const { return nullptr; }
	bool						  HasActorBegunPlay() const { return bBegun; }
	bool						  IsActorBeingDestroyed() const { return false; }
	bool						  IsActorInitialized() const { return true; }
	bool						  HasAuthority() const { return true; }
	FString						  GetActorLabel() const { return GetName(); }
	FString						  GetActorNameOrLabel() const { return GetName(); }
	bool						  ActorHasTag(FName) const { return false; }
	FActorTickFunction			  PrimaryActorTick;
	std::vector<UActorComponent*> Owned;
	USceneComponent*			  Root = nullptr;
	UWorld*						  World = nullptr;
	bool						  bBegun = false;
};
template <typename T>
T* UActorComponent::GetOwner() const
{
	return dynamic_cast<T*>(Owner);
}
class APawn : public AActor
{
public:
	static UClass* StaticClass()
	{
		static UClass C("Pawn", AActor::StaticClass(), &ShimConstruct<APawn>);
		return &C;
	}
	UClass*			   GetClass() const override { return StaticClass(); }
	APlayerController* GetController() const { return nullptr; }
	bool			   IsLocallyControlled() const { return true; }
	bool			   IsPlayerControlled() const { return true; }
};

enum ECollisionChannel
{
	ECC_WorldStatic,
	ECC_WorldDynamic,
	ECC_Pawn,
	ECC_Visibility,
	ECC_Camera,
	ECC_PhysicsBody
};
struct FHitResult
{
	bool							  bBlockingHit = false;
	bool							  bStartPenetrating = false;
	FVector							  Location = FVector::ZeroVector;
	FVector							  ImpactPoint = FVector::ZeroVector;
	FVector							  Normal = FVector::ZeroVector;
	FVector							  ImpactNormal = FVector::ZeroVector;
	float							  Distance = 0.0f;
	float							  Time = 1.0f;
	AActor*							  GetActor() const { return Hit; }
	UPrimitiveComponent*			  GetComponent() const { return nullptr; }
	AActor*							  Hit = nullptr;
	TWeakObjectPtr<UPhysicalMaterial> PhysMaterial;
};
struct FCollisionQueryParams
{
	FCollisionQueryParams() = default;
	template <typename N>
	FCollisionQueryParams(const N&, bool = false, const AActor* = nullptr)
	{
	}
	static FName NameOf() { return FName(); }
	void		 AddIgnoredActor(const AActor*) {}
	template <typename A>
	void AddIgnoredActors(const TArray<A>&)
	{
	}
	bool							   bTraceComplex = false;
	bool							   bReturnPhysicalMaterial = false;
	static const FCollisionQueryParams DefaultQueryParam;
};
#define SCENE_QUERY_STAT(X) FName(#X)
#define SCENE_QUERY_STAT_ONLY(X) FName(#X)
struct FCollisionObjectQueryParams
{
	FCollisionObjectQueryParams() = default;
	FCollisionObjectQueryParams(ECollisionChannel) {}
	void AddObjectTypesToQuery(ECollisionChannel) {}
};

struct FTimerHandle
{
	bool   IsValid() const { return Id != 0; }
	void   Invalidate() { Id = 0; }
	uint64 Id = 0;
};
/** Calls to be made later: on the next frame, or every so often. */
class FTimerManager
{
public:
	template <typename O, typename C>
	void SetTimer(FTimerHandle& H, O* Obj, void (C::*M)(), float Rate, bool bLoop = false, float First = -1.0f)
	{
		SetTimer(H, std::function<void()>([Obj, M] { (static_cast<C*>(Obj)->*M)(); }), Rate, bLoop, First);
	}
	void SetTimer(FTimerHandle& H, std::function<void()> Fn, float Rate, bool bLoop = false, float First = -1.0f)
	{
		ClearTimer(H);
		if (Rate > 0.0f)
		{
			Calls.push_back({ H.Id = ++Next, std::move(Fn), First >= 0.0f ? First : Rate, bLoop ? Rate : 0.0f });
		}
	}
	template <typename O, typename C>
	FTimerHandle SetTimerForNextTick(O* Obj, void (C::*M)())
	{
		return SetTimerForNextTick(std::function<void()>([Obj, M] { (static_cast<C*>(Obj)->*M)(); }));
	}
	FTimerHandle SetTimerForNextTick(std::function<void()> Fn)
	{
		Calls.push_back({ ++Next, std::move(Fn), 0.0, 0.0f });
		return FTimerHandle{ Next };
	}
	void ClearTimer(FTimerHandle& H)
	{
		Calls.erase(std::remove_if(Calls.begin(), Calls.end(), [&](const FCall& C) { return C.Id == H.Id; }), Calls.end());
		H.Id = 0;
	}
	void ClearAllTimersForObject(const void*) {}
	bool IsTimerActive(const FTimerHandle& H) const
	{
		return std::any_of(Calls.begin(), Calls.end(), [&](const FCall& C) { return C.Id == H.Id && H.Id != 0; });
	}
	void Tick(double Dt)
	{
		const uint64		Until = Next; // (one set by a call waits for the next frame)
		std::vector<uint64> Due;
		for (FCall& C : Calls)
		{
			C.Left -= Dt;
			if (C.Id <= Until && C.Left <= 0.0)
			{
				Due.push_back(C.Id);
			}
		}
		for (const uint64 Id : Due)
		{
			// (Until it is no longer due: one that comes round twice a frame is called twice. Unless another of this frame's, or itself,
			// has cleared it.)
			for (bool bAgain = true; bAgain;)
			{
				const auto C = std::find_if(Calls.begin(), Calls.end(), [&](const FCall& K) { return K.Id == Id; });
				if (C == Calls.end() || C->Left > 0.0)
				{
					break;
				}
				const std::function<void()> Fn = C->Fn;
				bAgain = C->Every > 0.0f;
				C->Left += C->Every;
				if (!bAgain)
				{
					Calls.erase(C);
				}
				Fn();
			}
		}
	}

private:
	struct FCall
	{
		uint64				  Id;
		std::function<void()> Fn;
		double				  Left;
		float				  Every;
	};
	std::vector<FCall> Calls;
	uint64			   Next = 0;
};
namespace EWorldType
{
	enum Type
	{
		None,
		Game,
		Editor,
		PIE
	};
} // namespace EWorldType
enum ENetMode
{
	NM_Standalone,
	NM_DedicatedServer,
	NM_ListenServer,
	NM_Client
};

class UWorld : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("World", UObject::StaticClass(), &ShimConstruct<UWorld>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
	UWorld* GetWorld() const override { return const_cast<UWorld*>(this); }
	/** A trace straight through the world: what the physics has there (whoever runs the world sets it). True with the first surface met. */
	std::function<bool(const FVector& From, const FVector& To, FHitResult& Out)> Trace;
	bool																		 LineTraceSingleByChannel(FHitResult& Out, const FVector& From, const FVector& To, ECollisionChannel, const FCollisionQueryParams& = FCollisionQueryParams()) const
	{
		Out = FHitResult();
		return Trace && Trace(From, To, Out);
	}
	bool LineTraceSingleByObjectType(FHitResult& Out, const FVector& From, const FVector& To, const FCollisionObjectQueryParams&, const FCollisionQueryParams& = FCollisionQueryParams()) const
	{
		Out = FHitResult();
		return Trace && Trace(From, To, Out);
	}
	double			   GetTimeSeconds() const { return Seconds; }
	double			   GetRealTimeSeconds() const { return Seconds; }
	double			   GetUnpausedTimeSeconds() const { return Seconds; }
	float			   GetDeltaSeconds() const { return Delta; }
	bool			   IsGameWorld() const { return true; }
	bool			   IsPaused() const { return false; }
	bool			   HasBegunPlay() const { return true; }
	bool			   bIsTearingDown = false;
	EWorldType::Type   WorldType = EWorldType::Game;
	ENetMode		   GetNetMode() const { return NM_Standalone; }
	APlayerController* GetFirstPlayerController() const { return nullptr; }
	FTimerManager&	   GetTimerManager() const { return Timers; }
	template <typename T>
	T* GetSubsystem() const
	{
		return nullptr;
	}
	/** One frame of every actor's components, each after what it must follow (its prerequisites, then its tick group). */
	void Tick(float DeltaSeconds);
	void Begin(AActor* A);

	std::vector<AActor*> Actors;
	/** (Ticking, and which group: what a component asks to know whether its own tick has gone by.) */
	bool				  bInTick = false;
	ETickingGroup		  TickGroup = TG_PrePhysics;
	double				  Seconds = 0.0;
	float				  Delta = 0.0f;
	mutable FTimerManager Timers;
};
inline UWorld* UActorComponent::GetWorld() const
{
	return Owner ? Owner->GetWorld() : nullptr;
}
template <typename T>
class TObjectIterator
{
public:
	explicit		 operator bool() const { return false; }
	TObjectIterator& operator++() { return *this; }
	T*				 operator*() const { return nullptr; }
	T*				 operator->() const { return nullptr; }
};
template <typename T>
class TActorIterator
{
public:
	explicit TActorIterator(const UWorld*) {}
	explicit		operator bool() const { return false; }
	TActorIterator& operator++() { return *this; }
	T*				operator*() const { return nullptr; }
	T*				operator->() const { return nullptr; }
};
class UWorldSubsystem : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("WorldSubsystem", UObject::StaticClass(), nullptr);
		return &C;
	}
};
struct FConsoleCommandWithWorldAndArgsDelegate
{
	template <typename F>
	static FConsoleCommandWithWorldAndArgsDelegate CreateLambda(F&& Fn)
	{
		return FConsoleCommandWithWorldAndArgsDelegate{ static_cast<F&&>(Fn) };
	}
	template <typename F>
	static FConsoleCommandWithWorldAndArgsDelegate CreateStatic(F&& Fn)
	{
		return CreateLambda(static_cast<F&&>(Fn));
	}
	std::function<void(const TArray<FString>&, UWorld*)> Fn;
};
/** A console command, for whoever runs one by its name. */
struct FAutoConsoleCommandWithWorldAndArgs
{
	FAutoConsoleCommandWithWorldAndArgs(const TCHAR* InName, const TCHAR*, FConsoleCommandWithWorldAndArgsDelegate D, uint32 = 0)
		: Name(InName), Fn(D.Fn) { All().push_back(this); }
	static std::vector<FAutoConsoleCommandWithWorldAndArgs*>& All()
	{
		static std::vector<FAutoConsoleCommandWithWorldAndArgs*> L;
		return L;
	}
	std::string											 Name;
	std::function<void(const TArray<FString>&, UWorld*)> Fn;
};
struct FAutoConsoleCommandWithWorld
{
	template <typename... A>
	explicit FAutoConsoleCommandWithWorld(A&&...)
	{
	}
};
struct FAutoConsoleCommand : FAutoConsoleCommandWithWorld
{
	using FAutoConsoleCommandWithWorld::FAutoConsoleCommandWithWorld;
};
struct FConsoleCommandWithWorldDelegate
{
	template <typename F>
	static FConsoleCommandWithWorldDelegate CreateLambda(F&&)
	{
		return {};
	}
	template <typename F>
	static FConsoleCommandWithWorldDelegate CreateStatic(F&&)
	{
		return {};
	}
};
struct FConsoleCommandDelegate
{
	template <typename F>
	static FConsoleCommandDelegate CreateLambda(F&&)
	{
		return {};
	}
};
inline uint64		  GFrameCounter = 0;
inline class UEngine* GEngine = nullptr;
class UEngine : public UObject
{
public:
	template <typename... A>
	void AddOnScreenDebugMessage(A&&...)
	{
	}
};

template <typename T, int32 N = 8>
class TInlineComponentArray : public TArray<T, TInlineAllocator<N>>
{
public:
	TInlineComponentArray() = default;
	explicit TInlineComponentArray(const AActor* A)
	{
		if (A)
		{
			A->GetComponents(*this);
		}
	}
};
enum ESceneDepthPriorityGroup
{
	SDPG_World = 0,
	SDPG_Foreground = 1
};
class APlayerController : public AActor
{
};
/** The rider's screen: there is none. */
class UDebugDrawService
{
public:
	template <typename D>
	static FDelegateHandle Register(const TCHAR*, D&&)
	{
		return FDelegateHandle();
	}
	static void Unregister(FDelegateHandle) {}
};
class UCanvas;
using FDebugDrawDelegate = TShimDelegate<void, UCanvas*, APlayerController*>;
/** What Unreal calls between frames; called by the host's own loop. */
class FTSTicker
{
public:
	struct FDelegateHandle
	{
		bool IsValid() const { return Id != 0; }
		void Reset() { Id = 0; }
		int	 Id = 0;
	};
	static FTSTicker& GetCoreTicker()
	{
		static FTSTicker T;
		return T;
	}
	template <typename F>
	FDelegateHandle AddTicker(const TCHAR*, float, F&& Fn)
	{
		Calls.push_back({ ++Next, std::function<bool(float)>(static_cast<F&&>(Fn)) });
		return FDelegateHandle{ Next };
	}
	static void RemoveTicker(FDelegateHandle H)
	{
		auto& C = GetCoreTicker().Calls;
		C.erase(std::remove_if(C.begin(), C.end(), [&](const auto& X) { return X.first == H.Id; }), C.end());
	}
	void Tick(float Dt)
	{
		for (auto C : std::vector<std::pair<int, std::function<bool(float)>>>(Calls))
		{
			if (!C.second(Dt))
			{
				RemoveTicker(FDelegateHandle{ C.first });
			}
		}
	}

private:
	std::vector<std::pair<int, std::function<bool(float)>>> Calls;
	int														Next = 0;
};
using FTickerDelegate = TShimDelegate<bool, float>;

#define SHIM_NO_DRAWING(Name) \
	template <typename... A>  \
	inline void Name(A&&...)  \
	{                         \
	}
SHIM_NO_DRAWING(DrawDebugString)
SHIM_NO_DRAWING(DrawDebugLine)
SHIM_NO_DRAWING(DrawDebugPoint)
SHIM_NO_DRAWING(DrawDebugSphere)
SHIM_NO_DRAWING(DrawDebugBox)
SHIM_NO_DRAWING(DrawDebugDirectionalArrow)
SHIM_NO_DRAWING(DrawDebugCircle)
SHIM_NO_DRAWING(DrawDebugCoordinateSystem)
SHIM_NO_DRAWING(DrawDebugCapsule)
SHIM_NO_DRAWING(DrawDebugCylinder)
#undef SHIM_NO_DRAWING
