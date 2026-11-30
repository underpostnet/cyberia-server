package sim

import (
	"testing"
	"time"

	"cyberia-server/game/content"
	"cyberia-server/game/world"
)

// cloneFixture is the skill fixture with item types: the player wears the hide
// and the gun, and holds the emitter that summons its double. Bots aggro at 8.
func cloneFixture(t *testing.T) (*Sim, *world.MapState, *world.Session) {
	t.Helper()
	s, ms, player := skillFixture(t)
	s.botAggroRange = 8
	if err := s.ReplaceObjectLayerCache(map[string]*content.ObjectLayer{
		"hide":    {Data: content.ObjectLayerData{Item: content.Item{Type: "skin"}}},
		"gun":     {Data: content.ObjectLayerData{Item: content.Item{Type: "weapon"}}},
		"emitter": {Data: content.ObjectLayerData{Item: content.Item{Type: "utility"}}},
		"bullet":  {Data: content.ObjectLayerData{Stats: content.Stats{Effect: 4}, Item: content.Item{Type: "skill"}}},
	}); err != nil {
		t.Fatal(err)
	}
	ms.Ap(player.ID).Layers = []world.ObjectLayerState{
		{ItemID: "emitter", Active: true, Quantity: 1},
		{ItemID: "hide", Active: true, Quantity: 1},
		{ItemID: "gun", Active: true, Quantity: 3},
	}
	return s, ms, player
}

// cloneOf casts the double of a caster and returns it.
func cloneOf(t *testing.T, s *Sim, ms *world.MapState, caster world.EntityID) world.EntityID {
	t.Helper()
	rolls(t, 0)
	if result := s.ActivateSkill(caster, ms, "echo", SkillAim{Mode: world.AimFacing}, time.Now()); !result.Accepted() {
		t.Fatalf("echo: %v", result.Outcome)
	}
	for id := range ms.OfKind(world.EntityBot) {
		if ms.Ag(id).Behavior == content.BehaviorClone && ms.Ag(id).CasterID == caster {
			return id
		}
	}
	t.Fatal("no clone")
	return 0
}

func TestADoppelgangerWearsASnapshotOfTheSkinAndTheWeaponOfItsCaster(t *testing.T) {
	s, ms, player := cloneFixture(t)
	clone := cloneOf(t, s, ms, player.ID)

	got := ms.Ap(clone).Layers
	want := []world.ObjectLayerState{{ItemID: "hide", Active: true, Quantity: 1}, {ItemID: "gun", Active: true, Quantity: 1}}
	if len(got) != len(want) || got[0] != want[0] || got[1] != want[1] {
		t.Fatalf("layers = %v, want %v: the skin and the weapon, one unit each, never the emitter", got, want)
	}
	if ms.Br(clone).AggroRange != 8 || ms.Ag(clone).OwnerID != player.ID || ms.Br(clone).ExpiresAt.IsZero() {
		t.Fatalf("aggro = %v, owner = %v, expires = %v", ms.Br(clone).AggroRange, ms.Ag(clone).OwnerID, ms.Br(clone).ExpiresAt)
	}
}

func TestAPlayerCloneShootsTheNearestHostileAndCastsNoOtherSkill(t *testing.T) {
	s, ms, player := cloneFixture(t)
	clone := cloneOf(t, s, ms, player.ID)
	ms.Ap(clone).Layers = append(ms.Ap(clone).Layers, world.ObjectLayerState{ItemID: "emitter", Active: true, Quantity: 1})
	far := world.EntityID(701)
	addBot(ms, 700, world.Transform{Pos: world.Vec2{X: 4, Y: 1}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{}, world.Motion{}, content.BehaviorHostile)
	addBot(ms, far, world.Transform{Pos: world.Vec2{X: 18, Y: 18}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{}, world.Motion{}, content.BehaviorHostile)

	if target := s.cloneTarget(ms, clone); target != 700 {
		t.Fatalf("target = %v, want the hostile bot in range", target)
	}
	ms.Mo(clone).Mode = world.IDLE
	s.updateClone(ms, clone)
	if got := summons(ms, clone); got[content.BehaviorSkill] != 1 || len(got) != 1 {
		t.Fatalf("summons = %v, want one projectile and never a clone", got)
	}
	if ms.Br(clone).CurrentTargetPlayer != 700 || ms.Mo(clone).Mode != world.WALKING {
		t.Fatalf("pursuit = %v, mode = %v: the clone pursues its target", ms.Br(clone).CurrentTargetPlayer, ms.Mo(clone).Mode)
	}
}

func TestAHostileBotTurnsOnAPlayerCloneNearerThanThePlayer(t *testing.T) {
	s, ms, player := cloneFixture(t)
	clone := cloneOf(t, s, ms, player.ID)
	ms.Tf(clone).Pos = world.Vec2{X: 12, Y: 12}
	addBot(ms, 700, world.Transform{Pos: world.Vec2{X: 14, Y: 12}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{AggroRange: 20}, world.Motion{}, content.BehaviorHostile)

	if target := s.hostileTarget(ms, 700); target != clone {
		t.Fatalf("target = %v, want the clone %v that stands nearer than the player", target, clone)
	}
	s.Despawn(ms, clone)
	if target := s.hostileTarget(ms, 700); target != player.ID {
		t.Fatalf("target = %v, want the player once the clone is gone", target)
	}
}

func TestACloneAndItsCasterNeverHitEachOtherAndItsHitCountsForItsCaster(t *testing.T) {
	s, ms, player := cloneFixture(t)
	clone := cloneOf(t, s, ms, player.ID)
	ms.Tf(clone).Pos = world.Vec2{X: 6, Y: 6}
	life := lifeOf(ms, clone)

	bullet(s, ms, 900, clone, ms.Tf(player.ID).Pos)
	bullet(s, ms, 901, player.ID, world.Vec2{X: 6, Y: 6})
	s.handleSkillCollisions(ms)
	if lifeOf(ms, player.ID) != 100 || lifeOf(ms, clone) != life {
		t.Fatalf("player = %v, clone = %v: one side never hits itself", lifeOf(ms, player.ID), lifeOf(ms, clone))
	}
	s.Despawn(ms, 900)
	s.Despawn(ms, 901)

	addBot(ms, 700, world.Transform{Pos: world.Vec2{X: 15, Y: 15}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{}, world.Motion{}, content.BehaviorHostile)
	bullet(s, ms, 902, clone, world.Vec2{X: 15, Y: 15})
	s.handleSkillCollisions(ms)
	if ledger := ms.Mt(700).DamageLedger; ledger[player.ID] != 100-lifeOf(ms, 700) || ledger[player.ID] == 0 || ledger[clone] != 0 {
		t.Fatalf("ledger = %v: the hit of the clone counts for its caster", ledger)
	}
}

func TestAFallenCloneLeavesNothingAndNeverRespawns(t *testing.T) {
	s, ms, player := cloneFixture(t)
	s.EntityDefaultBuilds = []content.EntityTypeDefaultConfig{
		{EntityType: "bot", LiveItemIDs: []string{"hide"}, DropItemIDs: []string{"gun"}},
	}
	clone := cloneOf(t, s, ms, player.ID)
	ms.Tf(clone).Pos = world.Vec2{X: 6, Y: 6}
	ms.Vt(clone).Life = 1
	addBot(ms, 700, world.Transform{Pos: world.Vec2{X: 15, Y: 15}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{}, world.Motion{}, content.BehaviorHostile)
	bullet(s, ms, 900, 700, world.Vec2{X: 6, Y: 6})
	bullet(s, ms, 901, 700, world.Vec2{X: 6, Y: 6})

	s.handleSkillCollisions(ms)
	if ms.IsKind(clone, world.EntityBot) {
		t.Fatal("the fallen clone must leave the map at once")
	}
	if got := drops(ms); len(got) != 0 {
		t.Fatalf("drops = %v: a clone drops nothing, though it wears its caster's skin", got)
	}
}

func TestABotCloneFightsThePlayerItsCasterPursues(t *testing.T) {
	s, ms, player := cloneFixture(t)
	caster := world.EntityID(700)
	addBot(ms, caster, world.Transform{Pos: world.Vec2{X: 5, Y: 5}, Size: world.Vec2{X: 1, Y: 1}}, &world.Brain{AggroRange: 6}, world.Motion{}, content.BehaviorHostile)
	ms.Ap(caster).Layers = []world.ObjectLayerState{
		{ItemID: "hide", Active: true, Quantity: 1},
		{ItemID: "gun", Active: true, Quantity: 1},
		{ItemID: "emitter", Active: true, Quantity: 1},
	}
	nearer := onlinePlayer(s, ms, "b", world.Vec2{X: 6, Y: 5})
	ms.Br(caster).CurrentTargetPlayer = player.ID
	clone := cloneOf(t, s, ms, caster)

	if ms.Br(clone).AggroRange != 6 || ms.Ag(clone).OwnerID != 0 {
		t.Fatalf("aggro = %v, owner = %v: a bot clone takes the aggro range of its caster", ms.Br(clone).AggroRange, ms.Ag(clone).OwnerID)
	}
	if target := s.cloneTarget(ms, clone); target != player.ID {
		t.Fatalf("target = %v, want the player its caster pursues", target)
	}
	ms.Br(caster).CurrentTargetPlayer = 0
	if target := s.cloneTarget(ms, clone); target != nearer.ID {
		t.Fatalf("target = %v, want the nearest player", target)
	}
}
