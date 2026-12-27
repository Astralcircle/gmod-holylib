// If set it will include code to fallback when it couldn't replace IVP, in cases where for example holylib wasn't loaded by the ghostinj.dll
#define PHYSENV_INCLUDEIVPFALLBACK 1
#define PHYSENV_C 1
#if CUSTOM_VPHYSICS_BUILD
#include "physics_holylib.h"
#endif
#include "LuaInterface.h"
#include "module.h"
#include "lua.h"
#include <chrono>
#include <cmath>
#include <vector>
//#include "sourcesdk/ivp_classes.h"
#include <vphysics_interface.h>
//#include "sourcesdk/cphysicsobject.h"
//#include "sourcesdk/cphysicsenvironment.h"
#include <detouring/classproxy.hpp>
#include "player.h"
#include "shareddefs.h"
#include "tier1/tier1.h"
#define DLL_TOOLS
#include "detours.h"
#include "tier0/icommandline.h"

#if CUSTOM_VPHYSICS_BUILD
#define private public
#include "physics_environment.h" // has to be before physics_object.h
#undef private
#include "physics_object.h"
#endif

#if defined(PHYSENV_INCLUDEIVPFALLBACK) || !defined(CUSTOM_VPHYSICS_BUILD)
#undef IVP_IF
#include "ivp_old/ivp_classes.h"
#include "ivp_old/ivp_types.h"
#include "ivp_old/cphysicsenvironment.h"
#include "ivp_old/cphysicsobject.h"
#endif

#if !defined(CUSTOM_VPHYSICS_BUILD)
using CPhysicsEnvironment = GMODSDK::CPhysicsEnvironment;
using CPhysicsObject = GMODSDK::CPhysicsObject;
#endif

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

class CPhysEnvModule : public IModule
{
public:
	void Init(CreateInterfaceFn* appfn, CreateInterfaceFn* gamefn) override;
	void LuaInit(GarrysMod::Lua::ILuaInterface* pLua, bool bServerInit) override;
	void LuaShutdown(GarrysMod::Lua::ILuaInterface* pLua) override;
	void InitDetour(bool bPreServer) override;
	void Shutdown() override;
	const char* Name() override { return "physenv"; };
	int Compatibility() override { return LINUX32 | LINUX64; };
};

static CPhysEnvModule g_pPhysEnvModule;
IModule* pPhysEnvModule = &g_pPhysEnvModule;

// physenv.SetAvgLagThreshold(ms) enables a five-second rolling average per environment.
// Profile collisions for one step on a threshold crossing or an explicit Lua request.
class CPhysicsLagWindow
{
public:
	using Clock = std::chrono::steady_clock;
	using Duration = Clock::duration;
	static constexpr float WindowSeconds = 5.0f;

	void BeginFrame(double thresholdMs, int tick, size_t windowTicks)
	{
		m_HookTime = {};
		// With AVG disabled, a forced profile reports just this tick's time.
		if (!windowTicks && m_Ticks.empty())
		{
			if (tick != m_iTick)
				m_TickTime = {};
			m_iTick = tick;
			return;
		}

		if (windowTicks != m_Ticks.size() || tick < m_iTick || (int64_t)tick - m_iTick > (int64_t)windowTicks)
		{
			m_Ticks.assign(windowTicks, Duration{});
			m_iTick = tick;
			m_iNext = 0;
			m_TickTime = {};
			m_Total = {};
			m_bFull = false;
			m_bOverloaded = false;
			return;
		}

		// IVP can run several times in one server tick. Commit its total only once;
		// ticks without a simulation in this environment contribute zero.
		if (tick == m_iTick)
			return;

		while (m_iTick < tick)
		{
			m_Total += m_TickTime - m_Ticks[m_iNext];
			m_Ticks[m_iNext] = m_TickTime;
			m_TickTime = {};
			++m_iTick;
			if (++m_iNext == windowTicks)
			{
				m_iNext = 0;
				m_bFull = true;
			}
		}
		if (!m_bFull)
			return;

		const bool overloaded = thresholdMs > 0 && AverageMs() >= thresholdMs;
		if (overloaded && !m_bOverloaded)
			StartProfile();
		m_bOverloaded = overloaded;
	}

	double AverageMs() const
	{
		// Forced reports also work while the five-second window is filling.
		const auto total = m_bFull ? m_Total : m_Total + m_TickTime;
		const size_t count = m_bFull ? m_Ticks.size() : m_iNext + 1;
		// Round to Lua's double precision even on x87.
		const auto totalNs = std::chrono::duration_cast<std::chrono::nanoseconds>(total).count();
		const volatile double averageMs = totalNs / (count * 1'000'000.0);
		return averageMs;
	}

	void StartProfile()
	{
		if (m_bProfiling)
			return;

		m_bProfiling = true;
		m_CollisionTime = {};
	}

	bool IsProfiling() const { return m_bProfiling; }

	struct Report
	{
		IPhysicsObject* first = nullptr;
		IPhysicsObject* second = nullptr;
	};

	template <typename IsValid>
	Report FinishProfile(IsValid isValid)
	{
		Report report;
		m_bProfiling = false;
		Duration firstTime{}, secondTime{};
		for (const auto& entry : m_Objects)
		{
			if (entry.second <= secondTime || !isValid(entry.first))
				continue;

			if (entry.second > firstTime)
			{
				report.second = report.first;
				secondTime = firstTime;
				report.first = entry.first;
				firstTime = entry.second;
			} else {
				report.second = entry.first;
				secondTime = entry.second;
			}
		}
		m_Objects.clear();
		return report;
	}

	void ExcludeHookTime(Duration elapsed)
	{
		m_HookTime += elapsed;
	}

	// IVP calls the collision functions recursively. Subtract time already charged
	// to nested pairs and time spent in the Lua lag hook from the outer interval.
	Clock::time_point CollisionTime(Clock::time_point now) const
	{
		return now - m_CollisionTime - m_HookTime;
	}

	void EndCollision(IPhysicsObject* first, IPhysicsObject* second, Clock::time_point start, Clock::time_point now)
	{
		auto elapsed = CollisionTime(now) - start;
		m_CollisionTime += elapsed;
		if (first)
			m_Objects[first] += elapsed;
		if (second && second != first)
			m_Objects[second] += elapsed;
	}

	void RemoveObject(IPhysicsObject* object)
	{
		if (IsProfiling())
			m_Objects.erase(object);
	}

	Duration EndFrame(Duration elapsed)
	{
		elapsed -= m_HookTime;
		m_TickTime += elapsed;
		return elapsed;
	}

private:
	unordered_map<IPhysicsObject*, Duration> m_Objects;
	bool m_bProfiling = false;
	Duration m_HookTime{};
	Duration m_CollisionTime{};
	std::vector<Duration> m_Ticks;
	Duration m_TickTime{};
	Duration m_Total{};
	int m_iTick = 0;
	size_t m_iNext = 0;
	bool m_bFull = false;
	bool m_bOverloaded = false;
};

enum class IVP_SkipType {
	//IVP_NoCall = -2, // Were not in our expected simulation, so don't handle anything.
	IVP_None = -1, // We didn't ask lua yet. So make the lua call.

	// Lua Enums
	IVP_NoSkip,
	IVP_SkipImpact,
	IVP_SkipSimulation,
	IVP_LastSkipType,
};
static thread_local IVP_SkipType pCurrentSkipType = IVP_SkipType::IVP_None;

#define TOSTRING( var ) var ? "true" : "false"

struct ILuaPhysicsEnvironment;
static inline ILuaPhysicsEnvironment* RegisterPhysicsEnvironment(IPhysicsEnvironment* pEnv);
static inline void UnregisterPhysicsEnvironment(IPhysicsEnvironment* pEnv);
void CheckPhysicsLag(CPhysicsObject* pObject1, CPhysicsObject* pObject2);

static bool g_bReplacedIVP = false;
using PhysicsClock = CPhysicsLagWindow::Clock;
static thread_local auto pCurrentTime = PhysicsClock::now();
static double g_LagThreshold = 100; // 100 ms
static double g_AvgLagThreshold = 0;
static thread_local CPhysicsLagWindow* g_pLagWindow = nullptr;
static thread_local bool g_pIsInPhysicsLagCall = false;

// RaphaelIT7 (ToDo): We should probably use a std::shared_mutex
static unordered_map<IPhysicsEnvironment*, ILuaPhysicsEnvironment*> g_pEnvironmentToLua;
static unordered_map<IPhysicsObject*, ILuaPhysicsEnvironment*> g_pObjects; // contains all IPhysicsObject that exist

// RaphaelIT7 (ToDo):
// It's driving me insane, somehow it's at 160 but there is A LOT that is supposed to be before it....
// The entire layout of IVP_Real_Object is a mess and I don't want to figure that out rn
#if ARCHITECTURE_IS_X86
static constexpr size_t IVP_REAL_OBJECT_CLIENT_DATA_OFFSET = 0x0A0;
#else
static constexpr size_t IVP_REAL_OBJECT_CLIENT_DATA_OFFSET = 0x100;
#endif
static inline CPhysicsObject* GetClientDataFromGModObject(GMODSDK::IVP_Real_Object* pObj)
{
	if (!pObj)
		return nullptr;

	// Offset can easily be found in IVP_Real_Object constructor (It's the very last instruction load & store)
	CPhysicsObject* pPhys = (CPhysicsObject*)*(void**)((char*)pObj + IVP_REAL_OBJECT_CLIENT_DATA_OFFSET);

	return pPhys;
}

#if CUSTOM_VPHYSICS_BUILD
#define IVPHolyLib_OVERRIDE override
#else
#define IVPHolyLib_OVERRIDE
#endif
class IVPHolyLib
#if CUSTOM_VPHYSICS_BUILD
	: public IVP_HolyLib_Callbacks
#endif
{
public:
	~IVPHolyLib() IVPHolyLib_OVERRIDE {};

	bool CheckLag(const char* strFunctionName, void* pObject1, void* pObject2) IVPHolyLib_OVERRIDE
	{
		CheckPhysicsLag(static_cast<CPhysicsObject*>(pObject1), static_cast<CPhysicsObject*>(pObject2));

		return ShouldSkip();
	}

	void OnEnvironmentCreated(IPhysicsEnvironment* pEnvironment) IVPHolyLib_OVERRIDE
	{
		RegisterPhysicsEnvironment(pEnvironment);
	}

	void OnEnvironmentDestroyed(IPhysicsEnvironment* pEnvironment) IVPHolyLib_OVERRIDE
	{
		UnregisterPhysicsEnvironment(pEnvironment);
	}

	void SimulationBegin() IVPHolyLib_OVERRIDE
	{
		pCurrentTime = PhysicsClock::now();
		pCurrentSkipType = IVP_SkipType::IVP_None;
	}

	void SimulationFinish() IVPHolyLib_OVERRIDE
	{
		pCurrentSkipType = IVP_SkipType::IVP_None;
	}
	
	bool ShouldSkip() IVPHolyLib_OVERRIDE
	{
		return ((int)pCurrentSkipType) > 0;
	}
};

static IVPHolyLib g_pIVPHolyLib;

GMODPush_LuaClass(IPhysicsObject, GarrysMod::Lua::Type::PhysObj);

static void CallPhysicsLag(double simulationTime, IPhysicsObject* pObject1, IPhysicsObject* pObject2, bool isAvg)
{
	if (g_pIsInPhysicsLagCall || !Lua::PushHook("HolyLib:OnPhysicsLag"))
		return;

	g_Lua->PushNumber(simulationTime);
	Push_IPhysicsObject(g_Lua, pObject1);
	Push_IPhysicsObject(g_Lua, pObject2);
	g_Lua->PushBool(isAvg);

	g_pIsInPhysicsLagCall = true;
	pCurrentTime = PhysicsClock::now();
	if (g_Lua->CallFunctionProtected(5, 1, true))
	{
		int pType = (int)g_Lua->GetNumber(-1);
		if (pType >= (int)IVP_SkipType::IVP_LastSkipType || pType < -1)
			pType = (int)IVP_SkipType::IVP_NoSkip;

		pCurrentSkipType = (IVP_SkipType)pType;
		g_Lua->Pop(1);
	}
	g_pIsInPhysicsLagCall = false;
}

void CheckPhysicsLag(CPhysicsObject* pObject1, CPhysicsObject* pObject2)
{
	if (pCurrentSkipType != IVP_SkipType::IVP_None || g_pIsInPhysicsLagCall)
		return;

	auto now = PhysicsClock::now();
	auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - pCurrentTime).count();
	if (elapsed > g_LagThreshold)
	{
		CallPhysicsLag((double)elapsed, pObject1, pObject2, false);
		if (g_pLagWindow)
			g_pLagWindow->ExcludeHookTime(PhysicsClock::now() - now);
	}
}

IPhysics* g_pPhysics = nullptr;
static thread_local bool g_pIsInPostPhysicsLagCall = false;
static void PostPhysicsLag(CPhysicsEnvironment* pEnvironment, PhysicsClock::duration elapsed)
{
	if (pCurrentSkipType != IVP_SkipType::IVP_None && !g_pIsInPostPhysicsLagCall && Lua::PushHook("HolyLib:PostPhysicsLag"))
	{
		g_Lua->PushNumber((double)std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());

		g_pIsInPostPhysicsLagCall = true;
		bool bPrevious = false;
		const bool tracked = pEnvironment != nullptr;
		if (!tracked)
			pEnvironment = (CPhysicsEnvironment*)g_pPhysics->GetActiveEnvironmentByIndex(0);
		else if (g_pEnvironmentToLua.find(pEnvironment) == g_pEnvironmentToLua.end())
			pEnvironment = nullptr;

		if (pEnvironment)
		{
			bPrevious = pEnvironment->IsInSimulation();
			pEnvironment->m_inSimulation = false; // ToDo: Jolt needs support
		}

		pCurrentTime = PhysicsClock::now(); // Update timer.
		g_Lua->CallFunctionProtected(2, 0, true);

		if (pEnvironment && (!tracked || g_pEnvironmentToLua.find(pEnvironment) != g_pEnvironmentToLua.end()))
			pEnvironment->m_inSimulation = bPrevious;

		g_pIsInPostPhysicsLagCall = false;
	}
}

#if PHYSENV_INCLUDEIVPFALLBACK
static bool bIsJoltPhysics = false; // if were using jolt, a lot of things need to change.
class IVP_Mindist;

static Symbols::IVP_Mindist_Base_get_objects func_IVP_Mindist_Base_get_objects;
class CCollisionTimer
{
public:
	explicit CCollisionTimer(void* mindist, bool checkLag = true)
	{
		if (!func_IVP_Mindist_Base_get_objects || g_pIsInPhysicsLagCall)
			return;
		const bool profiling = g_pLagWindow && g_pLagWindow->IsProfiling();
		if (!profiling && (!checkLag || pCurrentSkipType != IVP_SkipType::IVP_None))
			return;

		GMODSDK::IVP_Real_Object* objects[2] = {};
		func_IVP_Mindist_Base_get_objects(mindist, objects);
		m_pFirst = GetClientDataFromGModObject(objects[0]);
		m_pSecond = GetClientDataFromGModObject(objects[1]);
		if (checkLag)
			CheckPhysicsLag(m_pFirst, m_pSecond);

		if (profiling && g_pLagWindow && pCurrentSkipType != IVP_SkipType::IVP_SkipSimulation)
			m_Start = g_pLagWindow->CollisionTime(PhysicsClock::now());
	}

	~CCollisionTimer()
	{
		if (m_Start != PhysicsClock::time_point{} && g_pLagWindow)
			g_pLagWindow->EndCollision(m_pFirst, m_pSecond, m_Start, PhysicsClock::now());
	}

private:
	CPhysicsObject* m_pFirst = nullptr;
	CPhysicsObject* m_pSecond = nullptr;
	PhysicsClock::time_point m_Start{};
};

static Detouring::Hook detour_IVP_Mindist_do_impact;
static void hook_IVP_Mindist_do_impact(IVP_Mindist* mindist)
{
	if (pCurrentSkipType == IVP_SkipType::IVP_SkipImpact)
		return;

	CCollisionTimer timer(mindist, false);
	detour_IVP_Mindist_do_impact.GetTrampoline<Symbols::IVP_Mindist_do_impact>()(mindist);
}

static Detouring::Hook detour_IVP_Mindist_simulate_time_event;
static void hook_IVP_Mindist_simulate_time_event(GMODSDK::IVP_Mindist* mindist, void* environment)
{
	CCollisionTimer timer(mindist);
	if (pCurrentSkipType == IVP_SkipType::IVP_SkipSimulation)
		return;

	detour_IVP_Mindist_simulate_time_event.GetTrampoline<Symbols::IVP_Mindist_simulate_time_event>()(mindist, environment);
}

static Detouring::Hook detour_IVP_Mindist_update_exact_mindist_events;
static void hook_IVP_Mindist_update_exact_mindist_events(GMODSDK::IVP_Mindist* mindist, GMODSDK::IVP_BOOL allow_hull_conversion, GMODSDK::IVP_MINDIST_EVENT_HINT event_hint)
{
	CCollisionTimer timer(mindist);
	if (pCurrentSkipType == IVP_SkipType::IVP_SkipSimulation)
		return;

	detour_IVP_Mindist_update_exact_mindist_events.GetTrampoline<Symbols::IVP_Mindist_update_exact_mindist_events>()(mindist, allow_hull_conversion, event_hint);
}

static Detouring::Hook detour_IVP_Mindist_Minimize_Solver_p_minimize_PP;
static GMODSDK::IVP_MRC_TYPE hook_IVP_Mindist_Minimize_Solver_p_minimize_PP(GMODSDK::IVP_Mindist_Minimize_Solver* mindistMinimizeSolver, const GMODSDK::IVP_Compact_Edge *A, const GMODSDK::IVP_Compact_Edge *B, IVP_Cache_Ledge_Point *m_cache_A, IVP_Cache_Ledge_Point *m_cache_B)
{
	CCollisionTimer timer(mindistMinimizeSolver->mindist);
	return detour_IVP_Mindist_Minimize_Solver_p_minimize_PP.GetTrampoline<Symbols::IVP_Mindist_Minimize_Solver_p_minimize_PP>()(mindistMinimizeSolver, A, B, m_cache_A, m_cache_B);
}

static Detouring::Hook detour_IVP_OV_Element_add_oo_collision;
static void hook_IVP_OV_Element_add_oo_collision(void* ovElement, GMODSDK::IVP_Collision* connector)
{
	if (!connector || !ovElement) // Simple NULL check missing. Yes ovElement can be NULL. Somehow.
		return;

	detour_IVP_OV_Element_add_oo_collision.GetTrampoline<Symbols::IVP_OV_Element_add_oo_collision>()(ovElement, connector);
}

static Detouring::Hook detour_IVP_OV_Element_remove_oo_collision;
static void hook_IVP_OV_Element_remove_oo_collision(void* ovElement, GMODSDK::IVP_Collision* connector)
{
	if (!connector || !ovElement) // Simple NULL check missing. Yes ovElement can be NULL. Somehow.
		return;

	detour_IVP_OV_Element_remove_oo_collision.GetTrampoline<Symbols::IVP_OV_Element_remove_oo_collision>()(ovElement, connector);
}

#endif

bool g_pForceOriginalIVP = false;
#if CUSTOM_VPHYSICS_BUILD
static Detouring::Hook detour_CreateInterface;
static void* hook_CreateInterface(const char *pName, int *pReturnCode)
{
	Msg("vphysics - CreateInterface: %s\n", pName);
	if (g_pForceOriginalIVP)
	{
		Msg("vphysics(original) - CreateInterface: %s\n", pName);
		return detour_CreateInterface.GetTrampoline<CreateInterfaceFn>()(pName, pReturnCode);
	}

	return Sys_GetFactoryThis()(pName, pReturnCode);
}
#endif

LUA_FUNCTION_STATIC(physenv_SetLagThreshold)
{
	g_LagThreshold = LUA->CheckNumber(1);

	return 0;
}

LUA_FUNCTION_STATIC(physenv_GetLagThreshold)
{
	LUA->PushNumber(g_LagThreshold);

	return 1;
}

LUA_FUNCTION_STATIC(physenv_SetPhysSkipType)
{
	int pType = (int)LUA->CheckNumber(1);
	pCurrentSkipType = (IVP_SkipType)pType;

	return 0;
}

LUA_FUNCTION_STATIC(physenv_GetPhysSkipType)
{
	LUA->PushNumber((int)pCurrentSkipType);
	return 1;
}

LUA_FUNCTION_STATIC(physenv_ShouldSkip)
{
	LUA->PushBool(g_pIVPHolyLib.ShouldSkip());
	return 1;
}

class CPhysicsInterface : public CTier1AppSystem<IPhysics>
{
public: // private? Naaaa I beg to differ
	CUtlVector<IPhysicsEnvironment *>	m_envList;
};

void CPhysEnvModule::Init(CreateInterfaceFn* appfn, CreateInterfaceFn* gamefn)
{
	if (appfn[0])
	{
		g_pPhysics = (IPhysics*)appfn[0](VPHYSICS_INTERFACE_VERSION, nullptr);
	} else {
		SourceSDK::FactoryLoader vphysics_loader("vphysics");
		g_pPhysics = vphysics_loader.GetInterface<IPhysics>(VPHYSICS_INTERFACE_VERSION);
	}

	Detour::CheckValue("get interface", "g_pPhysics", g_pPhysics != nullptr);
}

//PushReferenced_LuaClass(IPhysicsObject) // This will later cause so much pain when they become Invalid XD
//Get_LuaClass(IPhysicsObject, "IPhysicsObject")
// Fking idiot, it's a gmod class!!
static inline bool IsRegisteredPhysicsObject(IPhysicsObject* pObject);
#if CUSTOM_VPHYSICS_BUILD
GMODGet_LuaClass(IPhysicsObject, GarrysMod::Lua::Type::PhysObj, "PhysObj",
	if (!(g_pPhysicsHolyLib != nullptr ? g_pPhysicsHolyLib->IsValidObject(pVar) : IsRegisteredPhysicsObject(pVar)) && bError) {
		LUA->ThrowError(triedNull_IPhysicsObject.c_str());
	}
);
#else // I don't like that this is duplicate, since we had to remove the g_pPhysicsHolyLib
GMODGet_LuaClass(IPhysicsObject, GarrysMod::Lua::Type::PhysObj, "PhysObj",
	if (!(IsRegisteredPhysicsObject(pVar)) && bError) {
		LUA->ThrowError(triedNull_IPhysicsObject.c_str());
	}
);
#endif

#if defined(SYSTEM_WINDOWS) && PHYSENV_INCLUDEIVPFALLBACK
extern void hook_CPhysicsEnvironment_DestroyObject(GMODSDK::CPhysicsEnvironment* pEnvironment, IPhysicsObject* pObject);
class CPhysicsEnvironmentProxy : public Detouring::ClassProxy<IPhysicsEnvironment, CPhysicsEnvironmentProxy> {
public:
	CPhysicsEnvironmentProxy(IPhysicsEnvironment* env) {
		if (Detour::CheckValue("initialize", "CPhysicsEnvironmentProxy", Initialize(env)))
			Detour::CheckValue("CPhysicsEnvironment::DestroyObject", Hook(&IPhysicsEnvironment::DestroyObject, &CPhysicsEnvironmentProxy::DestroyObject));
	}

	void DeInit()
	{
		UnHook(&IPhysicsEnvironment::DestroyObject);
	}

	void DestroyObject(IPhysicsObject* pObject)
	{
		hook_CPhysicsEnvironment_DestroyObject((GMODSDK::CPhysicsEnvironment*)This(), pObject);
	}
};
#endif

#if PHYSENV_INCLUDEIVPFALLBACK
static inline void RegisterPhysicsObject(ILuaPhysicsEnvironment* pEnv, IPhysicsObject* pObject);
#endif
struct ILuaPhysicsEnvironment
{
	ILuaPhysicsEnvironment(IPhysicsEnvironment* env)
	{
		pEnvironment = env;
		//g_pEnvironmentToLua[env] = this;
#if defined(SYSTEM_WINDOWS) && PHYSENV_INCLUDEIVPFALLBACK
		pEnvironmentProxy = std::make_unique<CPhysicsEnvironmentProxy>(env);
#endif

#if PHYSENV_INCLUDEIVPFALLBACK
		int iCount;
		IPhysicsObject** pList = (IPhysicsObject**)pEnvironment->GetObjectList(&iCount);
		for (int i = 0; i < iCount; ++i)
		{
			RegisterPhysicsObject(this, pList[i]);
		}
#endif
	}

	~ILuaPhysicsEnvironment()
	{
		if (g_pLagWindow == &lagWindow)
			g_pLagWindow = nullptr;

		//g_pEnvironmentToLua.erase(g_pEnvironmentToLua.find(pEnvironment));
#if defined(SYSTEM_WINDOWS) && PHYSENV_INCLUDEIVPFALLBACK
		pEnvironmentProxy->DeInit();
#endif
		//g_pPhysics->DestroyEnvironment(pEnvironment);
		pEnvironment = nullptr;

#if PHYSENV_INCLUDEIVPFALLBACK
		for (IPhysicsObject* pObject : pObjects)
		{
			auto it = g_pObjects.find(pObject);
			if (it != g_pObjects.end())
				g_pObjects.erase(it);
		}

		pObjects.clear();
#endif

		//if (pCollisionSolver)
		//	delete pCollisionSolver;

		//if (pCollisionEvent)
		//	delete pCollisionEvent;
	}

#if PHYSENV_INCLUDEIVPFALLBACK
	inline void RegisterObject(IPhysicsObject* pObject)
	{
		auto it = pObjects.find(pObject);
		if (it == pObjects.end())
			pObjects.insert(pObject);
	}

	inline void UnregisterObject(IPhysicsObject* pObject)
	{
		lagWindow.RemoveObject(pObject);
		auto it = pObjects.find(pObject);
		if (it != pObjects.end())
			pObjects.erase(it);
	}

	inline bool HasObject(IPhysicsObject* pObject)
	{
		auto it = pObjects.find(pObject);
		return it != pObjects.end();
	}
#endif

#if PHYSENV_INCLUDEIVPFALLBACK
	unordered_set<IPhysicsObject*> pObjects;
#endif
	
	CPhysicsLagWindow lagWindow;
	IVP_SkipType pendingSkip = IVP_SkipType::IVP_None;
	IPhysicsEnvironment* pEnvironment = nullptr;
#if defined(SYSTEM_WINDOWS) && PHYSENV_INCLUDEIVPFALLBACK
	std::unique_ptr<CPhysicsEnvironmentProxy> pEnvironmentProxy = nullptr;
#endif
	//CLuaPhysicsCollisionSolver* pCollisionSolver = nullptr;
	//CLuaPhysicsCollisionEvent* pCollisionEvent = nullptr;
};

static void ResetLagWindows(double threshold)
{
	g_AvgLagThreshold = threshold;
	g_pLagWindow = nullptr;
	for (auto& entry : g_pEnvironmentToLua)
	{
		entry.second->lagWindow = CPhysicsLagWindow{};
		entry.second->pendingSkip = IVP_SkipType::IVP_None;
	}
}

LUA_FUNCTION_STATIC(physenv_SetAvgLagThreshold)
{
	if (!ThreadInMainThread())
		LUA->ThrowError("SetAvgLagThreshold must be called on the main thread");

	double threshold = LUA->CheckNumber(1);
	if (!std::isfinite(threshold) || threshold < 0)
		LUA->ArgError(1, "Expected a finite, non-negative threshold in milliseconds");

	if (threshold != g_AvgLagThreshold)
		ResetLagWindows(threshold);
	return 0;
}

LUA_FUNCTION_STATIC(physenv_GetAvgLagThreshold)
{
	LUA->PushNumber(g_AvgLagThreshold);
	return 1;
}

#if PHYSENV_INCLUDEIVPFALLBACK
extern CGlobalVars* gpGlobals;
static bool g_bForceLagPending = false;
static Detouring::Hook detour_IVP_Event_Manager_Standard_simulate_time_events;

static void ResetPhysicsLag()
{
	g_bForceLagPending = false;
	ResetLagWindows(0);
}

static void BeginLagFrame(ILuaPhysicsEnvironment* pEnv)
{
	g_pLagWindow = &pEnv->lagWindow;
	const bool trackAverage = g_AvgLagThreshold > 0 && gpGlobals->interval_per_tick >= MINIMUM_TICK_INTERVAL;
	const int windowTicks = trackAverage ? MAX(1, TIME_TO_TICKS(CPhysicsLagWindow::WindowSeconds)) : 0;
	g_pLagWindow->BeginFrame(g_AvgLagThreshold, gpGlobals->tickcount, windowTicks);
}

static void ReportPhysicsProfile(ILuaPhysicsEnvironment* pEnv)
{
	const auto report = pEnv->lagWindow.FinishProfile([pEnv](IPhysicsObject* object) {
		return pEnv->HasObject(object);
	});
	const auto spikeSkip = pCurrentSkipType;
	pCurrentSkipType = IVP_SkipType::IVP_None;
	CallPhysicsLag(pEnv->lagWindow.AverageMs(), report.first, report.second, true);

	// Lua can destroy the environment or reset the window in the hook.
	if (g_pLagWindow && g_pIVPHolyLib.ShouldSkip())
		pEnv->pendingSkip = pCurrentSkipType;
	if (pCurrentSkipType == IVP_SkipType::IVP_None)
		pCurrentSkipType = spikeSkip;
}

LUA_FUNCTION_STATIC(physenv_ForceCheckLag)
{
	if (!ThreadInMainThread())
		LUA->ThrowError("ForceCheckLag must be called on the main thread");

	if (g_pIsInPhysicsLagCall)
		return 0;

	// Outside a simulation, wait for the next actual step, even across paused ticks.
	if (g_pLagWindow)
		g_pLagWindow->StartProfile();
	else
		g_bForceLagPending = true;
	return 0;
}

static void hook_IVP_Event_Manager_Standard_simulate_time_events(void* eventmanager, void* timemanager, void* environment, GMODSDK::IVP_Time time)
{
	auto simulate = detour_IVP_Event_Manager_Standard_simulate_time_events.GetTrampoline<Symbols::IVP_Event_Manager_Standard_simulate_time_events>();
	if (g_pLagWindow || g_pIsInPhysicsLagCall || g_pIsInPostPhysicsLagCall)
	{
		simulate(eventmanager, timemanager, environment, time);
		return;
	}

	pCurrentSkipType = IVP_SkipType::IVP_None;
	CPhysicsEnvironment* pEnvironment = nullptr;
	ILuaPhysicsEnvironment* pEnv = nullptr;
	bool forced = false;
	if (gpGlobals && ThreadInMainThread())
	{
		for (const auto& entry : g_pEnvironmentToLua)
		{
			if (static_cast<GMODSDK::CPhysicsEnvironment*>(entry.first)->GetIVPEnvironment() != environment)
				continue;

			pEnvironment = static_cast<CPhysicsEnvironment*>(entry.first);
			pEnv = entry.second;
			pCurrentSkipType = pEnv->pendingSkip;
			pEnv->pendingSkip = IVP_SkipType::IVP_None;
			BeginLagFrame(pEnv);
			forced = g_bForceLagPending && g_pPhysics && entry.first == g_pPhysics->GetActiveEnvironmentByIndex(0);
			if (forced)
				g_pLagWindow->StartProfile();
			break;
		}
	}

	// The spike timer can be reset by Lua multiple times within a single step.
	const bool applyingSkip = pCurrentSkipType != IVP_SkipType::IVP_None;
	const auto start = PhysicsClock::now();
	pCurrentTime = start;
	simulate(eventmanager, timemanager, environment, time);
	if (!g_pLagWindow && pCurrentSkipType == IVP_SkipType::IVP_None)
		return;

	const auto end = PhysicsClock::now();
	auto postTime = end - pCurrentTime;
	if (g_pLagWindow)
	{
		const auto elapsed = g_pLagWindow->EndFrame(end - start);
		if (g_pLagWindow->IsProfiling())
		{
			// Consume the request only after the profiled step completes.
			if (forced)
				g_bForceLagPending = false;
			ReportPhysicsProfile(pEnv);
			postTime = elapsed;
		}
		g_pLagWindow = nullptr;
	}

	if (!applyingSkip)
		PostPhysicsLag(pEnvironment, postTime);
	pCurrentSkipType = IVP_SkipType::IVP_None;
}
#endif

/*
 * If it already exists it won't register it & just returns the existing one.
 */
static inline ILuaPhysicsEnvironment* RegisterPhysicsEnvironment(IPhysicsEnvironment* pEnv)
{
	auto it = g_pEnvironmentToLua.find(pEnv);
	if (it == g_pEnvironmentToLua.end())
	{
		ILuaPhysicsEnvironment* pLuaEnv = new ILuaPhysicsEnvironment(pEnv);
		g_pEnvironmentToLua[pEnv] = pLuaEnv;
		return pLuaEnv;
	}

	return it->second;
}

static inline void UnregisterPhysicsEnvironment(IPhysicsEnvironment* pEnv)
{
	auto it = g_pEnvironmentToLua.find(pEnv);
	if (it != g_pEnvironmentToLua.end())
	{
		delete it->second;
		g_pEnvironmentToLua.erase(it);
	}
}

static inline ILuaPhysicsEnvironment* GetPhysicsEnvironment(IPhysicsEnvironment* pEnv)
{
	auto it = g_pEnvironmentToLua.find(pEnv);
	if (it != g_pEnvironmentToLua.end())
		return it->second;

	return nullptr;
}

#if PHYSENV_INCLUDEIVPFALLBACK
static inline void RegisterPhysicsObject(ILuaPhysicsEnvironment* pEnv, IPhysicsObject* pObject)
{
	auto it = g_pObjects.find(pObject);
	if (it == g_pObjects.end())
		g_pObjects[pObject] = pEnv;

	pEnv->RegisterObject(pObject);
}

static inline void UnregisterPhysicsObject(ILuaPhysicsEnvironment* pEnv, IPhysicsObject* pObject)
{
	auto it = g_pObjects.find(pObject);
	if (it != g_pObjects.end())
		g_pObjects.erase(it);

	pEnv->UnregisterObject(pObject);
}

static inline bool IsRegisteredPhysicsObject(IPhysicsObject* pObject)
{
	auto it = g_pObjects.find(pObject);
	return it != g_pObjects.end();
}
#endif

static inline ILuaPhysicsEnvironment* GetPhysicsObjectLuaEnvironment(IPhysicsObject* pObject)
{
	auto it = g_pObjects.find(pObject);
	if (it != g_pObjects.end())
		return it->second;

	return nullptr;
}

/*
 * BUG: The engine likes to use PhysDestroyObject which will call DestroyObject on the wrong environment now.
 * Solution: If it was called on the main Environment, we loop thru all environments until we find our object and delete it.
 * 
 * Real Solution: The real soulution would be to let the IPhysicsObject store it's environment and have a method ::GetEnvironment and use that inside PhysDestroyObject to delete it properly.
 *				It would most likely require one to edit the vphysics dll for a clean and proper solution.
 *				Inside the engine there most likely would also be a CPhysicsObject::SetEnvironment method that would need to be added and called at all points, were it uses m_objects.AddToTail()
 */
#if PHYSENV_INCLUDEIVPFALLBACK
static Detouring::Hook detour_CPhysicsEnvironment_DestroyObject;
void hook_CPhysicsEnvironment_DestroyObject(GMODSDK::CPhysicsEnvironment* pEnvironment, IPhysicsObject* pObject)
{
	int foundIndex = -1;
	ILuaPhysicsEnvironment* pLuaEnvironment = GetPhysicsObjectLuaEnvironment(pObject);
	if (!pLuaEnvironment || !pLuaEnvironment->pEnvironment)
	{
		CBaseEntity* pEntity = (CBaseEntity*)pObject->GetGameData();
		Warning(PROJECT_NAME " - physenv: Failed to find environment of physics object.... How?!? (%p, %i, %s)\n", pEntity, pEntity ? pEntity->entindex() : -1, pEntity ? pEntity->edict()->GetClassName() : "NULL");
		return;
	}

	GMODSDK::CPhysicsEnvironment* pEnv = (GMODSDK::CPhysicsEnvironment*)pLuaEnvironment->pEnvironment;
	for (int i = pEnv->m_objects.Count(); --i >= 0; )
		if (pEnv->m_objects[i] == pObject)
			foundIndex = i;

	if (foundIndex == -1)
		return;

#if ARCHITECTURE_X86
	pEnv->m_objects.FastRemove(foundIndex);

	UnregisterPhysicsObject(pLuaEnvironment, pObject);
	//pEnv->DestroyObject(pObject);

	GMODSDK::CPhysicsObject* pPhysics = static_cast<GMODSDK::CPhysicsObject*>(pObject);
	// add this flag so we can optimize some cases
	pPhysics->AddCallbackFlags(CALLBACK_MARKED_FOR_DELETE);

	// was created/destroyed without simulating.  No need to wake the neighbors!
	if (foundIndex > pEnv->m_lastObjectThisTick)
		pPhysics->ForceSilentDelete();

	if (pEnv->m_inSimulation || pEnv->m_queueDeleteObject)
	{
		// don't delete while simulating
		pEnv->m_deadObjects.AddToTail(pObject);
	}
	else
	{
		pEnv->m_pSleepEvents->DeleteObject(pPhysics);
		delete pObject;
	}
#else // Required since 64x uses a different vphysics build and we don't want to corrupt member variables of the CPhysicsEnvironment
	detour_CPhysicsEnvironment_DestroyObject.GetTrampoline<Symbols::CPhysicsEnvironment_DestroyObject>()(pEnv, pObject);

	UnregisterPhysicsObject(pLuaEnvironment, pObject);
#endif
}

static Detouring::Hook detour_CPhysicsEnvironment_Restore;
bool hook_CPhysicsEnvironment_Restore(IPhysicsEnvironment* pEnv, physrestoreparams_t const& params)
{
	bool bSuccess = detour_CPhysicsEnvironment_Restore.GetTrampoline<Symbols::CPhysicsEnvironment_Restore>()(pEnv, params);
	if (bSuccess && params.type == PIID_IPHYSICSOBJECT)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		if (pLuaEnv)
			RegisterPhysicsObject(GetPhysicsEnvironment(pEnv), (IPhysicsObject*)(*params.ppObject));
	}

	return bSuccess;
}

static Detouring::Hook detour_CPhysicsEnvironment_TransferObject;
bool hook_CPhysicsEnvironment_TransferObject(IPhysicsEnvironment* pEnv, IPhysicsObject* pObject, IPhysicsEnvironment* pDestinationEnvironment)
{
	bool bSuccess = detour_CPhysicsEnvironment_TransferObject.GetTrampoline<Symbols::CPhysicsEnvironment_TransferObject>()(pEnv, pObject, pDestinationEnvironment);
	if (bSuccess)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		ILuaPhysicsEnvironment* pDestLuaEnv = GetPhysicsEnvironment(pDestinationEnvironment);
		if (pLuaEnv && pDestLuaEnv)
		{
			UnregisterPhysicsObject(pLuaEnv, pObject);
			RegisterPhysicsObject(pDestLuaEnv, pObject);
		}
	}

	return bSuccess;
}

static Detouring::Hook detour_CPhysicsEnvironment_CreateSphereObject;
IPhysicsObject* hook_CPhysicsEnvironment_CreateSphereObject(IPhysicsEnvironment* pEnv, float radius, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams, bool isStatic)
{
	IPhysicsObject* pObject = detour_CPhysicsEnvironment_CreateSphereObject.GetTrampoline<Symbols::CPhysicsEnvironment_CreateSphereObject>()(pEnv, radius, materialIndex, position, angles, pParams, isStatic);
	if (pObject)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		if (pLuaEnv)
			RegisterPhysicsObject(GetPhysicsEnvironment(pEnv), pObject);
	}

	return pObject;
}

static Detouring::Hook detour_CPhysicsEnvironment_UnserializeObjectFromBuffer;
IPhysicsObject* hook_CPhysicsEnvironment_UnserializeObjectFromBuffer(IPhysicsEnvironment* pEnv, void* pGameData, unsigned char* pBuffer, unsigned int bufferSize, bool enableCollisions)
{
	IPhysicsObject* pObject = detour_CPhysicsEnvironment_UnserializeObjectFromBuffer.GetTrampoline<Symbols::CPhysicsEnvironment_UnserializeObjectFromBuffer>()(pEnv, pGameData, pBuffer, bufferSize, enableCollisions);
	if (pObject)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		if (pLuaEnv)
			RegisterPhysicsObject(GetPhysicsEnvironment(pEnv), pObject);
	}

	return pObject;
}

static Detouring::Hook detour_CPhysicsEnvironment_CreatePolyObjectStatic;
IPhysicsObject* hook_CPhysicsEnvironment_CreatePolyObjectStatic(IPhysicsEnvironment* pEnv, const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams)
{
	IPhysicsObject* pObject = detour_CPhysicsEnvironment_CreatePolyObjectStatic.GetTrampoline<Symbols::CPhysicsEnvironment_CreatePolyObjectStatic>()(pEnv, pCollisionModel, materialIndex, position, angles, pParams);
	if (pObject)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		if (pLuaEnv)
			RegisterPhysicsObject(GetPhysicsEnvironment(pEnv), pObject);
	}

	return pObject;
}

static Detouring::Hook detour_CPhysicsEnvironment_CreatePolyObject;
IPhysicsObject* hook_CPhysicsEnvironment_CreatePolyObject(IPhysicsEnvironment* pEnv, const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams)
{
	IPhysicsObject* pObject = detour_CPhysicsEnvironment_CreatePolyObject.GetTrampoline<Symbols::CPhysicsEnvironment_CreatePolyObject>()(pEnv, pCollisionModel, materialIndex, position, angles, pParams);
	if (pObject)
	{
		ILuaPhysicsEnvironment* pLuaEnv = GetPhysicsEnvironment(pEnv);
		if (pLuaEnv)
			RegisterPhysicsObject(GetPhysicsEnvironment(pEnv), pObject);
	}

	return pObject;
}

static Detouring::Hook detour_CPhysicsEnvironment_D2;
void hook_CPhysicsEnvironment_D2(IPhysicsEnvironment* pEnv)
{
	UnregisterPhysicsEnvironment(pEnv);
	detour_CPhysicsEnvironment_D2.GetTrampoline<Symbols::CPhysicsEnvironment_D2>()(pEnv);
}

static Detouring::Hook detour_CPhysicsEnvironment_C2;
void hook_CPhysicsEnvironment_C2(IPhysicsEnvironment* pEnv)
{
	detour_CPhysicsEnvironment_C2.GetTrampoline<Symbols::CPhysicsEnvironment_C2>()(pEnv);
	RegisterPhysicsEnvironment(pEnv);
}
#endif

/*
 * BUG: In GMOD, this function checks the main IPhysicsEnvironment to see if the IPhysicsObject exists in it?
 * This causes all IPhysicsObject from other environments to be marked as invalid.
 * 
 * Gmod does this because it can't invalidate the userdata properly which means that calling a function like PhysObj:Wake could be called on a invalid pointer.
 * So they seem to have added this function as a workaround to check if the pointer Lua has is still valid.
 */
static Detouring::Hook detour_GMod_Util_IsPhysicsObjectValid;
static bool hook_GMod_Util_IsPhysicsObjectValid(IPhysicsObject* pObject)
{
	if (!pObject)
		return false;

	// This is what Gmod does. Gmod loops thru all physics objects of the main environment to check if the specific IPhysicsObject is part of it.
	/*int iCount = 0;
	IPhysicsObject** pList = (IPhysicsObject**)physenv->GetObjectList(&iCount);
	for (int i = 0; i < iCount; ++i)
	{
		if (pList[i] == pObject)
			return true;
	}*/

	// Should be O(1) now since were using a hash / unordered_map.
#if CUSTOM_VPHYSICS_BUILD
	if (g_bReplacedIVP)
	{
		return g_pPhysicsHolyLib->IsValidObject(pObject);
	} else
#endif
	{
		return IsRegisteredPhysicsObject(pObject);
	}
}

void CPhysEnvModule::LuaInit(GarrysMod::Lua::ILuaInterface* pLua, bool bServerInit)
{
	if (bServerInit)
		return;

	if (pLua == g_Lua)
	{
		CPhysicsInterface* pPhys = (CPhysicsInterface*)g_pPhysics;
		FOR_EACH_VEC(pPhys->m_envList, i)
		{
			// If we were enabled after the server was started, we should register all phys envs as the GMod::Util::IsPhysicsObjectValid depends on it.
			RegisterPhysicsEnvironment(pPhys->m_envList[i]);
		}
	}

	if (Util::PushTable(pLua, "physenv"))
	{
		Util::AddFunc(pLua, physenv_SetLagThreshold, "SetLagThreshold");
		Util::AddFunc(pLua, physenv_GetLagThreshold, "GetLagThreshold");
		Util::AddFunc(pLua, physenv_SetAvgLagThreshold, "SetAvgLagThreshold");
		Util::AddFunc(pLua, physenv_GetAvgLagThreshold, "GetAvgLagThreshold");
		Util::AddFunc(pLua, physenv_ForceCheckLag, "ForceCheckLag");
		Util::AddFunc(pLua, physenv_SetPhysSkipType, "SetPhysSkipType");
		Util::AddFunc(pLua, physenv_GetPhysSkipType, "GetPhysSkipType");
		Util::AddFunc(pLua, physenv_ShouldSkip, "ShouldSkip");

		Util::AddValue(pLua, (int)IVP_SkipType::IVP_None, "IVP_None");
		Util::AddValue(pLua, (int)IVP_SkipType::IVP_NoSkip, "IVP_NoSkip");
		Util::AddValue(pLua, (int)IVP_SkipType::IVP_SkipImpact, "IVP_SkipImpact");
		Util::AddValue(pLua, (int)IVP_SkipType::IVP_SkipSimulation, "IVP_SkipSimulation");
		Util::PopTable(pLua);
	}
}

void CPhysEnvModule::LuaShutdown(GarrysMod::Lua::ILuaInterface* pLua)
{
	if (pLua == g_Lua)
		ResetPhysicsLag();

	if (Util::PushTable(pLua, "physenv"))
	{
		Util::RemoveField(pLua, "SetLagThreshold");
		Util::RemoveField(pLua, "GetLagThreshold");
		Util::RemoveField(pLua, "SetAvgLagThreshold");
		Util::RemoveField(pLua, "GetAvgLagThreshold");
		Util::RemoveField(pLua, "ForceCheckLag");
		Util::RemoveField(pLua, "SetPhysSkipType");
		Util::RemoveField(pLua, "GetPhysSkipType");
		Util::RemoveField(pLua, "ShouldSkip");

		Util::RemoveField(pLua, "IVP_None");
		Util::RemoveField(pLua, "IVP_NoSkip");
		Util::RemoveField(pLua, "IVP_SkipImpact");
		Util::RemoveField(pLua, "IVP_SkipSimulation");
		Util::PopTable(pLua);
	}
}

static DLL_Handle g_pPhysicsModule = nullptr;
void CPhysEnvModule::InitDetour(bool bPreServer)
{
	if (bPreServer)
	{
#if CUSTOM_VPHYSICS_BUILD
		if (CommandLine()->FindParm("-holylib_replaceivp"))
		{
			g_pPhysicsModule = DLL_LoadModule("vphysics" DLL_EXTENSION, RTLD_LAZY); // Load it manually since rn it wasn't loaded yet.
			SourceSDK::FactoryLoader vphysics_loader("vphysics");
			Detour::Create(
				&detour_CreateInterface, CREATEINTERFACE_PROCNAME,
				vphysics_loader.GetModule(), Symbol::FromName(CREATEINTERFACE_PROCNAME),
				(void*)hook_CreateInterface, m_pID
			);

			SetIVPHolyLibCallbacks(&g_pIVPHolyLib);
			g_bReplacedIVP = true;
		} else {
			g_pPhysicsHolyLib = nullptr;
		}
#endif
		return;
	}

	if (g_pPhysicsModule)
	{
		DLL_UnloadModule(g_pPhysicsModule);
		g_pPhysicsModule = nullptr;
	}

#if PHYSENV_INCLUDEIVPFALLBACK
	if (g_pFullFileSystem)
	{
		FileHandle_t fileHandle = g_pFullFileSystem->Open("bin/vphysics_srv.so", "rb", "BASE_PATH");
		if (fileHandle)
		{
			int size = g_pFullFileSystem->Size(fileHandle);
			g_pFullFileSystem->Close(fileHandle);

			if (size < (500 * 1024)) // It's smaller than 500kb? Sus. Let's check for jolt.
			{
				FileFindHandle_t findHandle;
				const char *pFilename = g_pFullFileSystem->FindFirstEx("bin/vphysics_jolt_*.*", "BASE_PATH", &findHandle);
				bIsJoltPhysics = pFilename != nullptr;
				g_pFullFileSystem->FindClose(findHandle);
			}
		}

		if (bIsJoltPhysics)
		{
			Msg(PROJECT_NAME " - physenv: Detected vphysics-jolt usage.\n");
		}
	}

#if defined(SYSTEM_LINUX) && PHYSENV_INCLUDEIVPFALLBACK
	if (!bIsJoltPhysics && !g_bReplacedIVP)
	{
		SourceSDK::FactoryLoader vphysics_loader("vphysics");
		Detour::Create(
			&detour_IVP_Mindist_do_impact, "IVP_Mindist::do_impact",
			vphysics_loader.GetModule(), Symbols::IVP_Mindist_do_impactSym,
			(void*)hook_IVP_Mindist_do_impact, m_pID
		);

		Detour::Create(
			&detour_IVP_Event_Manager_Standard_simulate_time_events, "IVP_Event_Manager_Standard::simulate_time_events",
			vphysics_loader.GetModule(), Symbols::IVP_Event_Manager_Standard_simulate_time_eventsSym,
			(void*)hook_IVP_Event_Manager_Standard_simulate_time_events, m_pID
		);

		Detour::Create(
			&detour_IVP_Mindist_simulate_time_event, "IVP_Mindist::simulate_time_event",
			vphysics_loader.GetModule(), Symbols::IVP_Mindist_simulate_time_eventSym,
			(void*)hook_IVP_Mindist_simulate_time_event, m_pID
		);

		Detour::Create(
			&detour_IVP_Mindist_update_exact_mindist_events, "IVP_Mindist::update_exact_mindist_events",
			vphysics_loader.GetModule(), Symbols::IVP_Mindist_update_exact_mindist_eventsSym,
			(void*)hook_IVP_Mindist_update_exact_mindist_events, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_DestroyObject, "CPhysicsEnvironment::DestroyObject",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_DestroyObjectSym,
			(void*)hook_CPhysicsEnvironment_DestroyObject, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_Restore, "CPhysicsEnvironment::Restore",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_RestoreSym,
			(void*)hook_CPhysicsEnvironment_Restore, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_TransferObject, "CPhysicsEnvironment::TransferObject",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_TransferObjectSym,
			(void*)hook_CPhysicsEnvironment_TransferObject, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_CreateSphereObject, "CPhysicsEnvironment::CreateSphereObject",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_CreateSphereObjectSym,
			(void*)hook_CPhysicsEnvironment_CreateSphereObject, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_UnserializeObjectFromBuffer, "CPhysicsEnvironment::UnserializeObjectFromBuffer",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_UnserializeObjectFromBufferSym,
			(void*)hook_CPhysicsEnvironment_UnserializeObjectFromBuffer, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_CreatePolyObjectStatic, "CPhysicsEnvironment::CreatePolyObjectStatic",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_CreatePolyObjectStaticSym,
			(void*)hook_CPhysicsEnvironment_CreatePolyObjectStatic, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_CreatePolyObject, "CPhysicsEnvironment::CreatePolyObject",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_CreatePolyObjectSym,
			(void*)hook_CPhysicsEnvironment_CreatePolyObject, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_D2, "CPhysicsEnvironment::~CPhysicsEnvironment",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_D2Sym,
			(void*)hook_CPhysicsEnvironment_D2, m_pID
		);

		Detour::Create(
			&detour_CPhysicsEnvironment_C2, "CPhysicsEnvironment::CPhysicsEnvironment",
			vphysics_loader.GetModule(), Symbols::CPhysicsEnvironment_C2Sym,
			(void*)hook_CPhysicsEnvironment_C2, m_pID
		);

		Detour::Create(
			&detour_IVP_Mindist_Minimize_Solver_p_minimize_PP, "IVP_Mindist_Minimize_Solver::p_minimize_PP",
			vphysics_loader.GetModule(), Symbols::IVP_Mindist_Minimize_Solver_p_minimize_PPSym,
			(void*)hook_IVP_Mindist_Minimize_Solver_p_minimize_PP, m_pID
		);

		Detour::Create(
			&detour_IVP_OV_Element_add_oo_collision, "IVP_OV_Element::add_oo_collision",
			vphysics_loader.GetModule(), Symbols::IVP_OV_Element_add_oo_collisionSym,
			(void*)hook_IVP_OV_Element_add_oo_collision, m_pID
		);

		Detour::Create(
			&detour_IVP_OV_Element_remove_oo_collision, "IVP_OV_Element::remove_oo_collision",
			vphysics_loader.GetModule(), Symbols::IVP_OV_Element_remove_oo_collisionSym,
			(void*)hook_IVP_OV_Element_remove_oo_collision, m_pID
		);

		func_IVP_Mindist_Base_get_objects = (Symbols::IVP_Mindist_Base_get_objects)Detour::GetFunction(vphysics_loader.GetModule(), Symbols::IVP_Mindist_Base_get_objectsSym);
		Detour::CheckFunction((void*)func_IVP_Mindist_Base_get_objects, "IVP_Mindist_Base::get_objects");
	}
#endif
#endif

	if (!g_pModuleManager.IsUsingGhostInj()) // We return as else we'll break stuff.
	{
		Warning(PROJECT_NAME " - physenv: we weren't loaded early enough! use the ghostinj and ensure that holylib is loaded properly!\n");
		return;
	}

	SourceSDK::FactoryLoader server_loader("server");
	Detour::Create(
		&detour_GMod_Util_IsPhysicsObjectValid, "GMod::Util::IsPhysicsObjectValid",
		server_loader.GetModule(), Symbols::GMod_Util_IsPhysicsObjectValidSym,
		(void*)hook_GMod_Util_IsPhysicsObjectValid, m_pID
	);

	if (!detour_CPhysicsEnvironment_DestroyObject.IsValid() || !detour_CPhysicsEnvironment_CreatePolyObject.IsValid() || !detour_CPhysicsEnvironment_CreatePolyObjectStatic.IsValid())
	{
		Detour::DisableHook(&detour_GMod_Util_IsPhysicsObjectValid);
		Warning(PROJECT_NAME " - physenv: Removed GMod::Util::IsPhysicsObjectValid due to other detours failing to hook!\n");
	}
}

void CPhysEnvModule::Shutdown()
{
	ResetPhysicsLag();

	//DeleteAll_ILuaPhysicsEnvironment(); // >:( Why did I add it here.... ToDo: Move this to LuaShutdown after verifying that it should be fine there.

	// What tf are we even doing here....
	/*for (auto it = g_pEnvironmentToLua.begin(); it != g_pEnvironmentToLua.end(); )
	{
		delete it->second;
		it = g_pEnvironmentToLua.erase(it);
	}*/

	if (g_pPhysicsModule)
	{
		DLL_UnloadModule(g_pPhysicsModule);
		g_pPhysicsModule = nullptr;
		g_bReplacedIVP = false;
	}

	for (auto it = g_pEnvironmentToLua.begin(); it != g_pEnvironmentToLua.end(); ++it)
	{
		Msg(PROJECT_NAME " - physenv: Found remaining environment! (%p - %p)\n", it->first, it->second);
	}
}
