// RammsCore's own automation tests of its curb code, run without Unreal.
//
//     curb_tests [-v] [-p K/N] [part of a test's name ...]     -v: what they tell too; -p: every Nth of them, from the Kth
#include "Misc/AutomationTest.h"

#include "HAL/PlatformTime.h"

int main(int argc, char** argv)
{
	bool					 bVerbose = false;
	int						 Part = 1, Of = 1, At = 0;
	std::vector<std::string> Parts;
	for (int i = 1; i < argc; ++i)
	{
		if (std::strcmp(argv[i], "-v") == 0)
		{
			bVerbose = true;
		}
		else if (std::strcmp(argv[i], "-p") == 0 && i + 1 < argc)
		{
			if (std::sscanf(argv[++i], "%d/%d", &Part, &Of) != 2 || Of < 1 || Part < 1 || Part > Of)
			{
				std::fprintf(stderr, "-p %s is not K/N\n", argv[i]);
				return 2;
			}
		}
		else
		{
			Parts.push_back(argv[i]);
		}
	}
	// (A name that is none's: the tests asked for are not all there.)
	bool bLost = false;
	for (const std::string& P : Parts)
	{
		const auto& All = FAutomationTestBase::All();
		if (std::none_of(All.begin(), All.end(), [&](const FAutomationTestBase* T) { return T->Name.find(P) != std::string::npos; }))
		{
			std::printf("no test is called %s\n", P.c_str());
			bLost = true;
		}
	}
	int Ran = 0, Failed = 0;
	for (FAutomationTestBase* T : FAutomationTestBase::All())
	{
		bool bAsked = Parts.empty();
		for (const std::string& P : Parts)
		{
			bAsked |= T->Name.find(P) != std::string::npos;
		}
		if (!bAsked || At++ % Of != Part - 1)
		{
			continue;
		}
		const double Began = FPlatformTime::Seconds();
		bool		 bOk = false;
		try
		{
			bOk = T->RunTest(FString()) && T->Errors.empty();
		}
		catch (const std::exception& Wrong) // what Unreal would have stopped on
		{
			T->Errors.push_back(Wrong.what());
		}
		++Ran;
		Failed += bOk ? 0 : 1;
		std::printf("%s  %-70s %6.2f s\n", bOk ? "ok  " : "FAIL", T->Name.c_str(), FPlatformTime::Seconds() - Began);
		for (const std::string& E : T->Errors)
		{
			std::printf("      %s\n", E.c_str());
		}
		for (const std::string& I : T->Infos)
		{
			if (bVerbose)
			{
				std::printf("      . %s\n", I.c_str());
			}
		}
		std::fflush(stdout);
	}
	std::printf("%d of %d tests passed\n", Ran - Failed, Ran);
	return Failed || bLost || At == 0 ? 1 : 0;
}
