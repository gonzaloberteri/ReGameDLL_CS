/*
*   Source-engine-style rigid body physics for dropped items, backed by box3d
*   (Erin Catto's 3D physics engine, https://github.com/erincatto/box3d).
*
*   In stock GoldSrc a dropped weapon is a CWeaponBox using MOVETYPE_TOSS: the
*   engine gives it one crude bounce and it snaps flat. This module instead
*   drives the entity from a real rigid body: it tumbles, settles at a natural
*   orientation, slides down ramps and stacks against walls and other props.
*
*   The box3d world lives entirely server-side (this is the authoritative game
*   DLL), so the resting transform is networked to every client and pickup still
*   happens where the item physically lands.
*
*   Only plain engine types (Vector / CBaseEntity) appear in this header; all
*   box3d types stay inside phys_box3d.cpp so the rest of the DLL never sees them.
*/

#pragma once

class CBaseEntity;

// Register the live-tunable feel cvars (phys_*). Call once from GameDLLInit.
void Phys_InitCvars();

// Step the physics world once. Call exactly once per server frame, at the very
// top of StartFrame() so it runs even after the round ends. No-op when disabled.
void Phys_RunFrame();

// Turn an entity into a physics-simulated prop, seeded with an initial velocity
// (units/sec). The entity must already have its final model set. Switches the
// entity to MOVETYPE_NOCLIP so box3d owns its movement. No-op when disabled or
// if the entity is already registered.
void Phys_CreateProp(CBaseEntity *pEntity, const Vector &vecVelocity);

// Release the physics body owning this entity, if any. Safe to call on entities
// that were never registered. Removal is also detected automatically each frame,
// so this is only an early-out for known-good teardown paths.
void Phys_DestroyProp(CBaseEntity *pEntity);

// Shove a physics prop along `dir` with a strength scaled by `force` (e.g. bullet
// damage). Wakes a settled prop. No-op if the entity isn't a physics prop.
void Phys_ApplyImpulse(CBaseEntity *pEntity, const Vector &dir, float force);

// Shove any physics props whose bounding box the bullet segment start->end crosses.
// Called from the bullet code because props are SOLID_TRIGGER (bullet traces pass
// through them). No-op when disabled.
void Phys_TraceShot(const Vector &start, const Vector &end, const Vector &dir, float damage);

// True while the drop-physics feature is switched on (cvar mp_dropphysics != 0).
// Level 1 = dropped items (weapons, C4, kits); level 2 additionally simulates
// thrown grenades.
bool Phys_Enabled();

// True when thrown grenades should also be simulated (cvar mp_dropphysics >= 2).
bool Phys_GrenadesEnabled();
