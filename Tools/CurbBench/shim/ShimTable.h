// Data tables: rows by name, each read when it is first asked for as what it is asked for as.
#pragma once
#include "CoreMinimal.h"

struct FTableRowBase
{
	virtual ~FTableRowBase() = default;
};
/** An address of its own for each type of row. */
template <typename Row>
inline const char ShimRowKind = 0;

class UDataTable : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("DataTable", UObject::StaticClass(), &ShimConstruct<UDataTable>);
		return &C;
	}
	UClass* GetClass() const override { return StaticClass(); }
	/** The rows as Unreal exports a table to JSON: a list of objects, each with its Name. */
	void SetJson(const FShimValue& Rows)
	{
		for (const FShimValue& R : Rows.Items)
		{
			const FShimValue* Name = R.Field("Name");
			Given.push_back({ FName(Name ? Name->Word.c_str() : ""), R });
		}
	}
	template <typename Row>
	Row* FindRow(const FName& Name, const FString&, bool = true) const
	{
		for (const auto& G : Given)
		{
			if (G.first == Name)
			{
				return RowOf<Row>(G);
			}
		}
		return nullptr;
	}
	template <typename Row>
	Row* FindRow(const FName& Name, const TCHAR*, bool = true) const
	{
		return FindRow<Row>(Name, FString());
	}
	template <typename Row, typename F>
	void ForeachRow(const FString&, F&& Fn) const
	{
		for (const auto& G : Given)
		{
			Fn(G.first, *RowOf<Row>(G));
		}
	}
	template <typename Row, typename F>
	void ForeachRow(const TCHAR*, F&& Fn) const
	{
		ForeachRow<Row>(FString(), static_cast<F&&>(Fn));
	}
	template <typename Row, typename A>
	void GetAllRows(const TCHAR*, TArray<Row*, A>& Out) const
	{
		for (const auto& G : Given)
		{
			Out.Add(RowOf<Row>(G));
		}
	}
	TArray<FName> GetRowNames() const
	{
		TArray<FName> Out;
		for (const auto& G : Given)
		{
			Out.Add(G.first);
		}
		return Out;
	}
	const UScriptStruct* GetRowStruct() const { return nullptr; }
	int32				 Num() const { return static_cast<int32>(Given.size()); }
	/** What the rows read so far have that their struct does not, or could not be read: a line each. */
	mutable std::string Notes;

private:
	template <typename Row>
	Row* RowOf(const std::pair<FName, FShimValue>& G) const
	{
		std::shared_ptr<void>& Kept = Read[{ &G, &ShimRowKind<Row> }]; // (as each struct it is asked for as)
		if (!Kept)
		{
			std::shared_ptr<Row>  R = std::make_shared<Row>();
			FShimFieldVisitor	  Each(G.second);
			FShimPropertyVisitor& V = Each;
			R->VisitProperties(V);
			for (const std::string& P : Each.Problems)
			{
				Notes += G.first.ToString().Str() + "." + P + "\n";
			}
			for (const std::string& U : Each.Unknown())
			{
				Notes += U == "name" ? "" : G.first.ToString().Str() + "." + U + " unknown\n";
			}
			Kept = R;
		}
		return static_cast<Row*>(Kept.get());
	}
	std::vector<std::pair<FName, FShimValue>>									 Given;
	mutable std::map<std::pair<const void*, const void*>, std::shared_ptr<void>> Read;
};
class UBlueprintFunctionLibrary : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("BlueprintFunctionLibrary", UObject::StaticClass(), nullptr);
		return &C;
	}
};
class UDataAsset : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("DataAsset", UObject::StaticClass(), nullptr);
		return &C;
	}
};
using UPrimaryDataAsset = UDataAsset;
