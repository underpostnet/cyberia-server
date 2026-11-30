package sim

import (
	"math"

	"cyberia-server/game/content"
	"cyberia-server/game/world"
)

// summonDepth bounds the walk from a summon to the entity behind it: a
// projectile of a clone of a caster is two steps.
const summonDepth = 4

// summonerOf is the entity a projectile or a clone fights for: the player
// behind it, else its first caster that is no summon. Any other entity fights
// for itself.
func (s *Sim) summonerOf(ms *world.MapState, id world.EntityID) world.EntityID {
	for depth := 0; depth < summonDepth; depth++ {
		if !ms.IsKind(id, world.EntityBot) || !content.BehaviorIsSummon(ms.Ag(id).Behavior) {
			return id
		}
		if owner := ms.Ag(id).OwnerID; owner != 0 {
			return owner
		}
		id = ms.Ag(id).CasterID
	}
	return id
}

// sameSide reports whether a and b fight for one summoner: a caster, its
// clones and the projectiles of each.
func (s *Sim) sameSide(ms *world.MapState, a, b world.EntityID) bool {
	summoner := s.summonerOf(ms, a)
	return summoner != 0 && summoner == s.summonerOf(ms, b)
}

// livingPlayer reports whether a player on the map can be a target.
func livingPlayer(ms *world.MapState, id world.EntityID) bool {
	return ms.IsKind(id, world.EntityPlayer) && ms.Vt(id).Life > 0 && !ms.Vt(id).Ghost()
}

// nearest is the closest of the candidates to id within reach; 0 when none.
func nearest(ms *world.MapState, id world.EntityID, reach float64, candidates []world.EntityID) world.EntityID {
	pos := ms.Tf(id).Pos
	best, bestDist := world.EntityID(0), math.MaxFloat64
	for _, candidate := range candidates {
		at := ms.Tf(candidate).Pos
		if dist := math.Hypot(at.X-pos.X, at.Y-pos.Y); dist <= reach && dist < bestDist {
			best, bestDist = candidate, dist
		}
	}
	return best
}

// hostileTarget is the nearest enemy of a hostile bot within its aggro range:
// a living player, or a clone a player summoned, which draws its fire.
func (s *Sim) hostileTarget(ms *world.MapState, id world.EntityID) world.EntityID {
	var candidates []world.EntityID
	for p := range s.PlayersOn(ms) {
		if livingPlayer(ms, p.ID) {
			candidates = append(candidates, p.ID)
		}
	}
	for bot := range ms.OfKind(world.EntityBot) {
		if ms.Ag(bot).Behavior == content.BehaviorClone && !ms.Vt(bot).Ghost() && s.Sessions[s.summonerOf(ms, bot)] != nil {
			candidates = append(candidates, bot)
		}
	}
	return nearest(ms, id, ms.Br(id).AggroRange, candidates)
}

// cloneTarget is the enemy a clone fights within its aggro range. A clone of a
// player fights the nearest hostile bot. A clone of a bot fights the player its
// caster pursues while that player is in range, else the nearest player.
func (s *Sim) cloneTarget(ms *world.MapState, id world.EntityID) world.EntityID {
	reach := ms.Br(id).AggroRange
	var candidates []world.EntityID
	if s.Sessions[s.summonerOf(ms, id)] != nil {
		for bot := range ms.OfKind(world.EntityBot) {
			if ms.Ag(bot).Behavior == content.BehaviorHostile && !ms.Vt(bot).Ghost() {
				candidates = append(candidates, bot)
			}
		}
		return nearest(ms, id, reach, candidates)
	}
	if caster := ms.Ag(id).CasterID; ms.IsKind(caster, world.EntityBot) {
		if pursued := ms.Br(caster).CurrentTargetPlayer; livingPlayer(ms, pursued) {
			if target := nearest(ms, id, reach, []world.EntityID{pursued}); target != 0 {
				return target
			}
		}
	}
	for p := range s.PlayersOn(ms) {
		if livingPlayer(ms, p.ID) {
			candidates = append(candidates, p.ID)
		}
	}
	return nearest(ms, id, reach, candidates)
}

// face turns a bot toward target.
func face(ms *world.MapState, id, target world.EntityID) {
	dirX := ms.Tf(target).Pos.X - ms.Tf(id).Pos.X
	dirY := ms.Tf(target).Pos.Y - ms.Tf(id).Pos.Y
	if dirX != 0 || dirY != 0 {
		ms.Mo(id).Direction = directionFromVector(dirX, dirY)
	}
}

// pursue paths a bot to target when it acquires it or the target moved to
// another cell. It reports whether it set a new path.
func (s *Sim) pursue(ms *world.MapState, id, target world.EntityID) bool {
	bot := ms.Br(id)
	cell := world.Cell{X: int(math.Round(ms.Tf(target).Pos.X)), Y: int(math.Round(ms.Tf(target).Pos.Y))}
	if bot.CurrentTargetPlayer == target && bot.LastPursuitTargetPos == cell {
		return false
	}
	start := world.Cell{X: int(math.Round(ms.Tf(id).Pos.X)), Y: int(math.Round(ms.Tf(id).Pos.Y))}
	goal, err := ms.Pathfinder().FindClosestWalkablePoint(cell, ms.Tf(id).Size)
	if err != nil {
		return false
	}
	path, err := ms.Pathfinder().Astar(start, goal, ms.Tf(id).Size)
	if err != nil || len(path) == 0 {
		return false
	}
	bot.Path, bot.TargetPos = path, goal
	ms.Mo(id).Mode = world.WALKING
	bot.CurrentTargetPlayer, bot.LastPursuitTargetPos = target, cell
	return true
}

// release clears the pursuit of a bot that lost its target.
func release(bot *world.Brain) {
	if bot.CurrentTargetPlayer != 0 {
		bot.CurrentTargetPlayer = 0
		bot.LastPursuitTargetPos = world.Cell{X: -1, Y: -1}
	}
}

// wander paths an idle bot to a random walkable cell within its spawn radius.
// It reports the cell when it set a new path.
func (s *Sim) wander(ms *world.MapState, id world.EntityID) (world.Cell, bool) {
	bot := ms.Br(id)
	if ms.Mo(id).Mode == world.WALKING && len(bot.Path) > 0 {
		return world.Cell{}, false
	}
	target := s.randomPointWithinRadius(ms, bot.SpawnCenter, bot.SpawnRadius, ms.Tf(id).Size)
	if target.X < 0 {
		return world.Cell{}, false
	}
	start := world.Cell{X: int(math.Round(ms.Tf(id).Pos.X)), Y: int(math.Round(ms.Tf(id).Pos.Y))}
	path, err := ms.Pathfinder().Astar(start, target, ms.Tf(id).Size)
	if err != nil || len(path) == 0 {
		if len(bot.Path) == 0 {
			ms.Mo(id).Mode = world.IDLE
		}
		return world.Cell{}, false
	}
	bot.Path, bot.TargetPos = path, target
	ms.Mo(id).Mode = world.WALKING
	return target, true
}

// updateClone runs a clone: it stays near its caster, faces and pursues its
// target, and fires an attack skill at it while idle. It casts no other skill,
// so a clone never summons a clone.
func (s *Sim) updateClone(ms *world.MapState, id world.EntityID) {
	bot := ms.Br(id)
	if caster := ms.Ag(id).CasterID; ms.IsKind(caster, world.EntityBot) || ms.IsKind(caster, world.EntityPlayer) {
		bot.SpawnCenter = ms.Tf(caster).Pos
	}
	target := s.cloneTarget(ms, id)
	if target == 0 {
		release(bot)
		s.wander(ms, id)
		return
	}
	face(ms, id, target)
	if ms.Mo(id).Mode == world.IDLE {
		s.castAttackSkill(id, ms, ms.Tf(target).Pos)
	}
	s.pursue(ms, id, target)
}

// cloneLayers is the bounded snapshot a clone wears: the first active skin and
// the first active weapon of its caster, one unit each, never its stock. A
// caster with no skin lends its first active layer instead.
func (s *Sim) cloneLayers(layers []world.ObjectLayerState) []world.ObjectLayerState {
	var out []world.ObjectLayerState
	taken := map[string]bool{}
	for _, layer := range layers {
		itemType := s.ItemType(layer.ItemID)
		if !layer.Active || (itemType != "skin" && itemType != "weapon") || taken[itemType] {
			continue
		}
		taken[itemType] = true
		out = append(out, world.ObjectLayerState{ItemID: layer.ItemID, Active: true, Quantity: 1})
	}
	if taken["skin"] {
		return out
	}
	for _, layer := range layers {
		if layer.Active && s.ItemType(layer.ItemID) != "weapon" {
			return append([]world.ObjectLayerState{{ItemID: layer.ItemID, Active: true, Quantity: 1}}, out...)
		}
	}
	return out
}
