/*
*   Source-engine-style rigid body physics for dropped items, backed by box3d.
*   See phys_box3d.h for the design summary.
*
*   Architecture
*   ------------
*   box3d integrates the body under gravity and owns its ORIENTATION / angular
*   dynamics and prop-vs-prop contacts. The GoldSrc BSP owns TRANSLATION collision:
*   after each world step we sweep the body's move with UTIL_TraceHull and, on a
*   hit, clamp the body to the impact, reflect + damp its velocity and kick some
*   spin into it so it tumbles. This marries a rigid-body integrator to a BSP
*   engine without importing the map geometry into box3d.
*
*   The entity is driven with MOVETYPE_NOCLIP + SOLID_TRIGGER: NOCLIP stops the
*   engine applying its own gravity/collision (we own the origin), it is
*   != MOVETYPE_NONE so the client still interpolates angles smoothly, and
*   SOLID_TRIGGER keeps CWeaponBox::Touch pickup working. Because Touch gates on
*   FL_ONGROUND we raise that flag ourselves once a body settles.
*/

#include "precompiled.h"
#include "phys_box3d.h"

// box3d cvar defined in game.cpp / game.h
extern cvar_t dropphysics;

bool Phys_Enabled()
{
	return dropphysics.value != 0.0f;
}

bool Phys_GrenadesEnabled()
{
	return dropphysics.value >= 2.0f;
}

#if defined(REGAMEDLL_BOX3D)

#include <box3d/box3d.h>
#include <math.h>
#include <string.h>

// ------------------------------------------------------------------ tuning ---
namespace
{
const int   PHYS_MAX_PROPS   = 256;    // hard cap on simultaneous physics props
const int   PHYS_SUBSTEPS    = 4;      // box3d solver sub-steps per frame
const float PHYS_MAX_DT      = 0.05f;  // clamp long frames (avoids tunnelling)
const float PHYS_MAX_ANG     = 30.0f;  // clamp angular speed (rad/s)
const float PHYS_REST_SPEED  = 60.0f;  // box3d body sleep-threshold seed
const float PHYS_CONTACT_GAP = 2.0f;   // prop counts as touching the floor within this gap (units); above it is airborne/bouncing
const float PHYS_DEFAULT_HX  = 9.0f;   // fallback half-extents when model has none
const float PHYS_DEFAULT_HY  = 3.5f;
const float PHYS_DEFAULT_HZ  = 3.0f;

// Live-tunable feel parameters, driven by the in-game tuner (cl_dll/hud/phystune.cpp)
// or the console; registered in Phys_InitCvars(). A contact only bounces + tumbles
// above phys_impact_speed; slower contacts are inelastic so a prop settles instead
// of micro-bouncing on gravity forever.
cvar_t phys_restitution    = { "phys_restitution",     "0.35", 0, 0.0f, nullptr };
cvar_t phys_impact_speed   = { "phys_impact_speed",    "55",   0, 0.0f, nullptr };
cvar_t phys_impact_fric    = { "phys_impact_friction", "0.25", 0, 0.0f, nullptr };
cvar_t phys_rest_fric      = { "phys_rest_friction",   "0.60", 0, 0.0f, nullptr };
cvar_t phys_spin           = { "phys_spin",            "0.05", 0, 0.0f, nullptr };
cvar_t phys_ground_fric    = { "phys_ground_fric",     "0.70", 0, 0.0f, nullptr }; // per-frame horizontal slide friction while grounded (1 = frictionless)
cvar_t phys_ground_angdamp = { "phys_ground_angdamp",  "0.80", 0, 0.0f, nullptr };
cvar_t phys_rest_lin       = { "phys_rest_lin",        "12",   0, 0.0f, nullptr };
cvar_t phys_rest_ang       = { "phys_rest_ang",        "1.6",  0, 0.0f, nullptr };
cvar_t phys_rest_frames    = { "phys_rest_frames",     "10",   0, 0.0f, nullptr };
cvar_t phys_bullet_push    = { "phys_bullet_push",     "2.2",  0, 0.0f, nullptr };
cvar_t phys_spawn_spin     = { "phys_spawn_spin",      "6",    0, 0.0f, nullptr };
cvar_t phys_lift           = { "phys_lift",            "0.5",  0, 0.0f, nullptr };

const float DEG2RAD = (float)(M_PI / 180.0);
const float RAD2DEG = (float)(180.0 / M_PI);

struct PhysProp
{
	bool     used;
	edict_t *edict;
	int      serial;       // edict serial number, to detect edict recycling
	b3BodyId body;
	b3Vec3   halfExtents;
	b3Vec3   lastPos;       // body position before this frame's step (sweep start)
	int      restFrames;
	bool     grounded;
	bool     frozen;        // fully settled: box3d body asleep, we stop touching it
};

b3WorldId g_physWorld = b3_nullWorldId;
PhysProp  g_props[PHYS_MAX_PROPS];
char      g_physMapName[64];

// --------------------------------------------------------------- utilities ---
inline b3Vec3 ToB3(const Vector &v)      { b3Vec3 r = { v.x, v.y, v.z }; return r; }
inline Vector ToVec(const b3Vec3 &v)     { return Vector(v.x, v.y, v.z); }

// GoldSrc pev->angles (pitch,yaw,roll degrees) -> box3d world-orientation quat.
// The studio renderer displays a model as AngleMatrix(-pitch, yaw, roll), so we
// build the body's rotation directly from that basis. Only yaw is meaningful for
// a fresh drop (pitch/roll are 0), so a yaw quaternion is enough and dodges any
// matrix-transpose ambiguity.
b3Quat AnglesToQuat(const Vector &angles)
{
	b3Vec3 up = { 0.0f, 0.0f, 1.0f };
	return b3MakeQuatFromAxisAngle(up, angles.y * DEG2RAD);
}

// box3d world-orientation quat -> GoldSrc pev->angles. Inverse of AngleMatrix's
// basis (forward = column 0). The renderer negates pitch again before drawing,
// so we store the negated pitch here to cancel it out.
void QuatToAngles(b3Quat q, Vector &out)
{
	b3Vec3 fwd  = b3RotateVector(q, b3Vec3{ 1.0f, 0.0f, 0.0f });
	b3Vec3 left = b3RotateVector(q, b3Vec3{ 0.0f, 1.0f, 0.0f });
	b3Vec3 up   = b3RotateVector(q, b3Vec3{ 0.0f, 0.0f, 1.0f });

	float xyDist = sqrtf(fwd.x * fwd.x + fwd.y * fwd.y);
	float pitch, yaw, roll;

	if (xyDist > 0.001f)
	{
		yaw   = atan2f(fwd.y, fwd.x) * RAD2DEG;
		pitch = atan2f(-fwd.z, xyDist) * RAD2DEG;
		roll  = atan2f(left.z, up.z) * RAD2DEG;
	}
	else
	{
		// looking straight up/down: yaw and roll are degenerate
		yaw   = atan2f(-left.x, left.y) * RAD2DEG;
		pitch = atan2f(-fwd.z, xyDist) * RAD2DEG;
		roll  = 0.0f;
	}

	out.x = -pitch; // renderer re-negates pitch
	out.y = yaw;
	out.z = roll;
}

// --------------------------------------------------------------- registry ----
PhysProp *FindProp(const edict_t *e)
{
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		if (g_props[i].used && g_props[i].edict == e)
			return &g_props[i];
	}
	return nullptr;
}

PhysProp *AllocProp()
{
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		if (!g_props[i].used)
			return &g_props[i];
	}
	return nullptr; // at cap; the drop just falls back to engine toss
}

void FreeProp(PhysProp *p)
{
	if (B3_IS_NON_NULL(p->body))
		b3DestroyBody(p->body);

	memset(p, 0, sizeof(*p));
	p->body = b3_nullBodyId;
}

// ---------------------------------------------------------------- world -------
void DestroyWorld()
{
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		if (g_props[i].used)
			FreeProp(&g_props[i]);
	}

	if (b3World_IsValid(g_physWorld))
		b3DestroyWorld(g_physWorld);

	g_physWorld = b3_nullWorldId;
	g_physMapName[0] = '\0';
}

void EnsureWorld()
{
	// Recreate the world (and drop every body) whenever the map changes.
	const char *mapName = STRING(gpGlobals->mapname);
	if (b3World_IsValid(g_physWorld) && !strcmp(g_physMapName, mapName))
		return;

	DestroyWorld();

	float gravity = g_psv_gravity ? g_psv_gravity->value : 800.0f;

	b3WorldDef def = b3DefaultWorldDef();
	def.gravity = b3Vec3{ 0.0f, 0.0f, -gravity };
	def.enableSleep = true;
	def.workerCount = 1; // run serially inside the game DLL, no worker-thread pool
	def.restitutionThreshold = 40.0f; // units/sec, below this contacts don't bounce
	if (g_psv_maxvelocity)
		def.maximumLinearSpeed = g_psv_maxvelocity->value;

	g_physWorld = b3CreateWorld(&def);
	Q_strlcpy(g_physMapName, mapName);
}

// ------------------------------------------------------- collision + step ----
// Sweep a body's per-frame move against the world. On a hit, clamp to the impact
// and update box3d's velocity: a fast approach bounces + tumbles, a slow approach
// is absorbed inelastically so the prop can come to rest. Returns the resolved
// centre and sets outHit when world geometry was struck.
b3Vec3 ResolveWorld(PhysProp *p, const b3Vec3 &newPos, bool &outHit)
{
	outHit = false;
	Vector start = ToVec(p->lastPos);
	Vector end   = ToVec(newPos);

	TraceResult tr;
	UTIL_TraceHull(start, end, dont_ignore_monsters, point_hull, p->edict, &tr);

	if (tr.fStartSolid || tr.fAllSolid)
	{
		// Spawned or pushed inside geometry: nudge straight up and bleed speed.
		b3Vec3 lifted = p->lastPos;
		lifted.z += 1.0f;
		b3Body_SetLinearVelocity(p->body, b3Vec3{ 0.0f, 0.0f, 0.0f });
		outHit = true;
		return lifted;
	}

	if (tr.flFraction >= 1.0f)
		return newPos; // clear path

	outHit = true;
	Vector n   = tr.vecPlaneNormal;
	Vector hit = tr.vecEndPos + n * 0.03f; // tiny backoff so we don't re-embed

	Vector v  = ToVec(b3Body_GetLinearVelocity(p->body));
	float  vn = DotProduct(v, n);          // < 0 when moving into the surface
	Vector vNormal  = n * vn;
	Vector vTangent = v - vNormal;

	Vector vNew;
	if (-vn > phys_impact_speed.value)
	{
		// Hard hit: reflect (restitution) and set it tumbling.
		vNew = vTangent * (1.0f - phys_impact_fric.value) - vNormal * phys_restitution.value;
		Vector spin = CrossProduct(n, vTangent) * phys_spin.value;
		b3Body_SetAngularVelocity(p->body, ToB3(ToVec(b3Body_GetAngularVelocity(p->body)) + spin));
	}
	else
	{
		// Gentle/resting contact: kill the into-surface velocity entirely (no
		// bounce), scrub the sliding part, add no new spin.
		vNew = vTangent * (1.0f - phys_rest_fric.value);
	}

	b3Body_SetLinearVelocity(p->body, ToB3(vNew));
	return ToB3(hit);
}

void StepWorld(float dt)
{
	// Snapshot pre-step positions for the sweep (skip frozen bodies: box3d isn't
	// integrating them, so their position is already stable).
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		if (g_props[i].used && !g_props[i].frozen)
			g_props[i].lastPos = b3Body_GetPosition(g_props[i].body);
	}

	b3World_Step(g_physWorld, dt, PHYS_SUBSTEPS);

	float maxSpeed = g_psv_maxvelocity ? g_psv_maxvelocity->value : 3500.0f;

	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		PhysProp *p = &g_props[i];
		if (!p->used)
			continue;

		entvars_t *pev = &p->edict->v;
		b3Vec3 bodyPos = b3Body_GetPosition(p->body);

		// Frozen props stay put until something wakes them (a contact or a shot).
		if (p->frozen)
		{
			if ((ToVec(bodyPos) - ToVec(p->lastPos)).Length() > 1.0f)
				p->frozen = false; // woke up: fall through to normal handling
			else
			{
				pev->flags |= FL_ONGROUND;
				continue;
			}
		}

		// Clamp runaway linear/angular speed.
		Vector vel = ToVec(b3Body_GetLinearVelocity(p->body));
		if (vel.Length() > maxSpeed)
			b3Body_SetLinearVelocity(p->body, ToB3(vel.Normalize() * maxSpeed));

		Vector av = ToVec(b3Body_GetAngularVelocity(p->body));
		if (av.Length() > PHYS_MAX_ANG)
			b3Body_SetAngularVelocity(p->body, ToB3(av.Normalize() * PHYS_MAX_ANG));

		// World collision sweep.
		bool corrected = false;
		b3Vec3 newPos = ResolveWorld(p, bodyPos, corrected);

		// Ground probe: find the floor just below the (resolved) centre. `touching`
		// means the prop is genuinely on/near the floor -- NOT merely a few units above
		// it mid-bounce. Treating a mid-air prop as grounded would cancel its downward
		// velocity and freeze it in the air (the "bounces once then stops" bug).
		Vector probeStart = ToVec(newPos);
		Vector probeEnd   = probeStart - Vector(0, 0, p->halfExtents.z + 4.0f);
		TraceResult gtr;
		UTIL_TraceHull(probeStart, probeEnd, dont_ignore_monsters, point_hull, p->edict, &gtr);

		bool  probeHit = (gtr.flFraction < 1.0f) && (gtr.vecPlaneNormal.z > 0.7f);
		float floorZ   = gtr.vecEndPos.z;
		float gap      = probeHit ? (newPos.z - p->halfExtents.z - floorZ) : 1.0e9f;
		bool  touching = probeHit && gap < PHYS_CONTACT_GAP;

		if (touching)
		{
			Vector gv = ToVec(b3Body_GetLinearVelocity(p->body));
			bool bounced = false;

			// Floor contact: bounce when coming down fast enough, otherwise settle onto
			// it. Doing the bounce here (not just in the sweep) makes bouncing consistent
			// so a thrown gun keeps bouncing lower and lower instead of dying instantly.
			if (gv.z < 0.0f)
			{
				float approach = -gv.z;
				if (approach > phys_impact_speed.value)
				{
					gv.z = approach * phys_restitution.value; // reflect upward
					Vector htan(gv.x, gv.y, 0.0f);            // tumble from the horizontal slide
					b3Body_SetAngularVelocity(p->body, ToB3(ToVec(b3Body_GetAngularVelocity(p->body))
						+ CrossProduct(Vector(0, 0, 1), htan) * phys_spin.value));
					bounced = true;
				}
				else
				{
					gv.z = 0.0f; // too slow to bounce -> rest on the floor
				}
			}

			// Horizontal ground friction (kills the pool-ball slide).
			gv.x *= phys_ground_fric.value;
			gv.y *= phys_ground_fric.value;
			b3Body_SetLinearVelocity(p->body, ToB3(gv));

			// Bleed spin while settling, but never on an active bounce (would kill the tumble).
			if (!bounced)
				b3Body_SetAngularVelocity(p->body,
					ToB3(ToVec(b3Body_GetAngularVelocity(p->body)) * phys_ground_angdamp.value));

			// Sit on the surface.
			float restZ = floorZ + p->halfExtents.z + phys_lift.value;
			if (newPos.z < restZ) { newPos.z = restZ; corrected = true; }
		}

		if (corrected)
			b3Body_SetTransform(p->body, newPos, b3Body_GetRotation(p->body));

		// Rest detection on the corrected velocities (downward gravity already
		// cancelled above), requiring BOTH low linear and low angular speed.
		float linSpeed = ToVec(b3Body_GetLinearVelocity(p->body)).Length();
		float angSpeed = ToVec(b3Body_GetAngularVelocity(p->body)).Length();

		if (touching)
			pev->flags |= FL_ONGROUND; // enable pickup as soon as it is resting
		else
			pev->flags &= ~FL_ONGROUND;

		if (touching && linSpeed < phys_rest_lin.value && angSpeed < phys_rest_ang.value)
			p->restFrames++;
		else
			p->restFrames = 0;

		if (p->restFrames >= (int)phys_rest_frames.value)
		{
			// Settled: freeze the body so it stays put and stops eating CPU.
			b3Body_SetLinearVelocity(p->body, b3Vec3{ 0, 0, 0 });
			b3Body_SetAngularVelocity(p->body, b3Vec3{ 0, 0, 0 });
			b3Body_SetTransform(p->body, newPos, b3Body_GetRotation(p->body));
			b3Body_SetAwake(p->body, false);
			p->frozen  = true;
			p->lastPos = newPos; // reference for wake detection
		}

		p->grounded = touching;

		// Drive the entity from the body. UTIL_SetOrigin relinks it so pickup keeps
		// working after every teleport.
		UTIL_SetOrigin(pev, ToVec(newPos));
		QuatToAngles(b3Body_GetRotation(p->body), pev->angles);

		// We own the movement; keep the engine's NOCLIP integrator out of it.
		pev->velocity  = g_vecZero;
		pev->avelocity = g_vecZero;
	}
}

// Destroy bodies whose entity was removed or whose edict got recycled.
void ReapDeadProps()
{
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		PhysProp *p = &g_props[i];
		if (!p->used)
			continue;

		edict_t *e = p->edict;
		if (!e || e->free || e->serialnumber != p->serial || (e->v.flags & FL_KILLME))
			FreeProp(p);
	}
}

// Push a prop along dir with strength scaled by force; wakes a settled prop.
void ApplyImpulse(PhysProp *p, const Vector &dir, float force)
{
	Vector d = dir;
	if (d.Length() < 0.001f || force <= 0.0f)
		return;
	d = d.Normalize();

	float push = phys_bullet_push.value;
	Vector kick = d * (force * push);
	kick.z += force * push * 0.25f; // a little lift so it hops

	b3Body_SetLinearVelocity(p->body, ToB3(ToVec(b3Body_GetLinearVelocity(p->body)) + kick));

	Vector spin = CrossProduct(Vector(0, 0, 1), d) * (force * push * 0.15f);
	b3Body_SetAngularVelocity(p->body, ToB3(ToVec(b3Body_GetAngularVelocity(p->body)) + spin));

	b3Body_SetAwake(p->body, true);
	p->frozen     = false;
	p->restFrames = 0;
}

// Slab-method segment vs AABB overlap test. Vector has no operator[], so index
// the contiguous x/y/z floats directly.
bool SegmentAABB(const Vector &p0, const Vector &p1, const Vector &mn, const Vector &mx)
{
	const float *P0 = &p0.x, *P1 = &p1.x, *MN = &mn.x, *MX = &mx.x;
	float tmin = 0.0f, tmax = 1.0f;
	for (int a = 0; a < 3; a++)
	{
		float d = P1[a] - P0[a];
		if (fabsf(d) < 1e-6f)
		{
			if (P0[a] < MN[a] || P0[a] > MX[a])
				return false;
		}
		else
		{
			float inv = 1.0f / d;
			float t1 = (MN[a] - P0[a]) * inv;
			float t2 = (MX[a] - P0[a]) * inv;
			if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
			if (t1 > tmin) tmin = t1;
			if (t2 < tmax) tmax = t2;
			if (tmin > tmax)
				return false;
		}
	}
	return true;
}
} // namespace

// ================================================================ public =====
void Phys_InitCvars()
{
	CVAR_REGISTER(&phys_restitution);
	CVAR_REGISTER(&phys_impact_speed);
	CVAR_REGISTER(&phys_impact_fric);
	CVAR_REGISTER(&phys_rest_fric);
	CVAR_REGISTER(&phys_spin);
	CVAR_REGISTER(&phys_ground_fric);
	CVAR_REGISTER(&phys_ground_angdamp);
	CVAR_REGISTER(&phys_rest_lin);
	CVAR_REGISTER(&phys_rest_ang);
	CVAR_REGISTER(&phys_rest_frames);
	CVAR_REGISTER(&phys_bullet_push);
	CVAR_REGISTER(&phys_spawn_spin);
	CVAR_REGISTER(&phys_lift);
}

void Phys_RunFrame()
{
	if (!Phys_Enabled())
	{
		if (b3World_IsValid(g_physWorld))
			DestroyWorld();
		return;
	}

	EnsureWorld();
	if (!b3World_IsValid(g_physWorld))
		return;

	ReapDeadProps();

	float dt = gpGlobals->frametime;
	if (dt <= 0.0f)
		return;
	if (dt > PHYS_MAX_DT)
		dt = PHYS_MAX_DT;

	StepWorld(dt);
}

void Phys_CreateProp(CBaseEntity *pEntity, const Vector &vecVelocity)
{
	if (!Phys_Enabled() || !pEntity)
		return;

	EnsureWorld();
	if (!b3World_IsValid(g_physWorld))
		return;

	edict_t *e = pEntity->edict();
	if (!e || FindProp(e))
		return; // already simulated

	PhysProp *p = AllocProp();
	if (!p)
		return; // at the prop cap; leave it as a normal engine toss

	entvars_t *pev = pEntity->pev;

	// Half-extents from the model's bounding box, or a rifle-ish default when the
	// entity has a point-sized hull (weaponboxes are spawned zero-size).
	Vector size = pev->maxs - pev->mins;
	b3Vec3 half;
	half.x = size.x > 1.0f ? size.x * 0.5f : PHYS_DEFAULT_HX;
	half.y = size.y > 1.0f ? size.y * 0.5f : PHYS_DEFAULT_HY;
	half.z = size.z > 1.0f ? size.z * 0.5f : PHYS_DEFAULT_HZ;

	b3BodyDef bd = b3DefaultBodyDef();
	bd.type            = b3_dynamicBody;
	bd.position        = ToB3(pev->origin);
	bd.rotation        = AnglesToQuat(pev->angles);
	bd.linearVelocity  = ToB3(vecVelocity);
	float sp = phys_spawn_spin.value;
	bd.angularVelocity = b3Vec3{ RANDOM_FLOAT(-sp, sp), RANDOM_FLOAT(-sp, sp), RANDOM_FLOAT(-sp, sp) };
	bd.angularDamping  = 0.05f;
	bd.sleepThreshold  = PHYS_REST_SPEED;

	b3BodyId body = b3CreateBody(g_physWorld, &bd);

	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density                 = 1.0f;
	sd.baseMaterial.friction   = 0.6f;
	sd.baseMaterial.restitution = 0.1f;

	b3BoxHull hull = b3MakeBoxHull(half.x, half.y, half.z);
	b3CreateHullShape(body, &sd, &hull.base);

	p->used        = true;
	p->edict       = e;
	p->serial      = e->serialnumber;
	p->body        = body;
	p->halfExtents = half;
	p->lastPos     = bd.position;
	p->restFrames  = 0;
	p->grounded    = false;
	p->frozen      = false;

	// Hand movement over to box3d. Stays SOLID_TRIGGER so the player walks through
	// it to pick it up (SOLID_BBOX made players stand on / step over settled guns,
	// breaking pickup). Sizing the trigger to the model gives a comfortable pickup
	// volume. Shots shove it via Phys_TraceShot from the bullet code instead.
	pev->movetype  = MOVETYPE_NOCLIP;
	pev->solid     = SOLID_TRIGGER;
	UTIL_SetSize(pev, Vector(-half.x, -half.y, -half.z), Vector(half.x, half.y, half.z));
	pev->velocity  = g_vecZero;
	pev->avelocity = g_vecZero;
}

void Phys_DestroyProp(CBaseEntity *pEntity)
{
	if (!pEntity)
		return;

	PhysProp *p = FindProp(pEntity->edict());
	if (p)
		FreeProp(p);
}

void Phys_ApplyImpulse(CBaseEntity *pEntity, const Vector &dir, float force)
{
	if (!pEntity)
		return;
	PhysProp *p = FindProp(pEntity->edict());
	if (p)
		ApplyImpulse(p, dir, force);
}

void Phys_TraceShot(const Vector &start, const Vector &end, const Vector &dir, float damage)
{
	if (!Phys_Enabled() || damage <= 0.0f)
		return;

	// Props are SOLID_TRIGGER so the engine bullet trace passes through them. Shove
	// every prop whose AABB the bullet segment crosses (a penetrating round can nudge
	// several guns in a line; `end` is already clamped to where the bullet stopped).
	for (int i = 0; i < PHYS_MAX_PROPS; i++)
	{
		PhysProp *p = &g_props[i];
		if (!p->used)
			continue;

		Vector c  = p->edict->v.origin;
		Vector he = ToVec(p->halfExtents) + Vector(3, 3, 3); // margin for grazing shots
		if (SegmentAABB(start, end, c - he, c + he))
			ApplyImpulse(p, dir, damage);
	}
}

#else // !REGAMEDLL_BOX3D -- physics compiled out, everything is a no-op

void Phys_InitCvars() {}
void Phys_RunFrame() {}
void Phys_CreateProp(CBaseEntity *, const Vector &) {}
void Phys_DestroyProp(CBaseEntity *) {}
void Phys_ApplyImpulse(CBaseEntity *, const Vector &, float) {}
void Phys_TraceShot(const Vector &, const Vector &, const Vector &, float) {}

#endif // REGAMEDLL_BOX3D
