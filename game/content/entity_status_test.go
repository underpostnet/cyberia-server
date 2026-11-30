package content

import (
	"testing"

	"cyberia-server/game/world"
)

// A clone shows the side it fights for: the clone of a player stands with the
// players, the clone of a bot against them.
func TestACloneShowsTheSideOfItsCaster(t *testing.T) {
	alive := &world.Vitals{Life: 1, MaxLife: 1}
	if got := BotStatusIcon(&world.Agent{Behavior: BehaviorClone, OwnerID: 7}, alive); got != StatusPassive {
		t.Fatalf("player clone = %v, want passive", got)
	}
	if got := BotStatusIcon(&world.Agent{Behavior: BehaviorClone, CasterID: 9}, alive); got != StatusHostile {
		t.Fatalf("bot clone = %v, want hostile", got)
	}
}
