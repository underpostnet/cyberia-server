package sim

import (
	"time"

	"cyberia-server/game/content"
	"cyberia-server/game/world"
)

// executeDoppelgangerSkill is the "doppelganger" skill handler. It spawns a
// temporary combat clone of the caster, a player or a bot: it wears a snapshot
// of the active skin and the active weapon of its caster (cloneLayers), takes
// the aggro range of a bot caster or the world default, and fights the enemies
// of its caster (updateClone). It expires after its lifetime, and leaves
// nothing when it dies.
func (s *Sim) executeDoppelgangerSkill(ctx SkillContext) {
	ms, casterID := ctx.MapState, ctx.CasterID
	layers := s.cloneLayers(ms.Ap(casterID).Layers)
	if len(layers) == 0 {
		return
	}
	aggroRange := s.botAggroRange
	if ms.IsKind(casterID, world.EntityBot) && ms.Br(casterID).AggroRange > 0 {
		aggroRange = ms.Br(casterID).AggroRange
	}
	casterPos := ms.Tf(casterID).Pos
	clone := s.NewEntityID()
	ms.AddBrain(clone, &world.Brain{
		SpawnCenter: casterPos,
		SpawnRadius: s.doppelgangerSpawnRadius,
		AggroRange:  aggroRange,
		ExpiresAt:   time.Now().Add(content.SummonLifetime(s.doppelgangerLifetimeMs, s.CalculateStats(casterID, ms))),
	})
	ms.Spawn(clone, world.EntityData{Kind: world.EntityBot}, world.Transform{Pos: casterPos, Size: ms.Tf(casterID).Size}, world.Appearance{Layers: layers})
	ms.AddVitals(clone, world.Vitals{MaxLife: s.EntityBaseMaxLife, Life: s.EntityBaseMaxLife * s.doppelgangerInitialLifeFraction})
	ms.AddMotion(clone, world.Motion{})
	ms.AddAgent(clone, s.summonAgent(ms, content.BehaviorClone, casterID))
	ms.AddMortal(clone, &world.Mortal{})
	s.ApplyResistanceStat(clone, ms)
	ms.Vt(clone).Life = ms.Vt(clone).MaxLife
}
