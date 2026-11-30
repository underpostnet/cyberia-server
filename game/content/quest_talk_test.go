package content

import (
	"testing"

	"cyberia-server/game/world"
	"cyberia-server/game/world/worldtest"
	pb "cyberia-server/gen/proto"
)

// talkWorld places two bots that wear the skin "fence": the first stands on the
// cell of an action that binds the talk of quest "permit", the second carries
// no action. The player is on the talk step of "permit".
func talkWorld(t *testing.T) (*Content, *world.Session, world.EntityID, world.EntityID) {
	t.Helper()
	s, player := stacksPlayer(t, 0)
	s.store("fence", &ObjectLayer{Data: ObjectLayerData{Item: Item{Type: "skin"}}})
	ms := worldtest.Map(s.World)
	wear := func(id world.EntityID, cell float64) world.EntityID {
		worldtest.PlaceBot(s.World, id, world.Vitals{})
		ms.AddAgent(id, world.Agent{})
		ms.Ap(id).Layers = []world.ObjectLayerState{{ItemID: "fence", Active: true}}
		ms.Br(id).SpawnCenter = world.Vec2{X: cell, Y: cell}
		return id
	}
	stall, wanderer := wear(2, 4), wear(3, 9)
	s.questDefs = map[string]*CyberiaQuest{"permit": {Code: "permit", Steps: []QuestStep{
		{ID: "ask", Objectives: []QuestObjective{{Type: "talk", ItemID: "fence", Quantity: 1}}},
		{ID: "break", Objectives: []QuestObjective{{Type: "kill", ItemID: "sergeant", Quantity: 1}}},
	}}}
	s.BindActions([]string{"test"}, []*pb.CyberiaActionMessage{{
		Code: "fence-stall", SourceMapCode: "test", SourceCellX: 4, SourceCellY: 4, DialogCode: "default-fence",
		QuestDialogueCodes: []*pb.ActionQuestDialogue{{QuestCode: "permit", DialogCode: "quest-talk-permit"}},
	}})
	s.grantQuest(player, "permit")
	return s, player, stall, wanderer
}

// The skin identifies a talk target: a bot that wears it gives the quest talk
// bound to it, with or without an action of its own.
func TestEveryBotThatWearsTheTargetSkinGivesTheQuestTalk(t *testing.T) {
	s, player, stall, wanderer := talkWorld(t)
	ms := worldtest.Map(s.World)
	for _, bot := range []world.EntityID{stall, wanderer} {
		codes := s.BotQuestCodes(player, bot, ms)
		dialogs := s.PendingTalkDialogs(player, bot, ms, codes)
		if len(codes) != 1 || codes[0] != "permit" || dialogs[0] != "quest-talk-permit" {
			t.Fatalf("bot %d: codes %v, dialogs %v", bot, codes, dialogs)
		}
		if !s.BotHasActionableQuest(player, bot, ms) {
			t.Fatalf("bot %d must light the quest bit", bot)
		}
	}
}

// Only the quest talk advances a talk objective: the greeting of the skin
// never does, at any bot.
func TestOnlyTheQuestTalkAdvancesATalkObjective(t *testing.T) {
	s, player, _, _ := talkWorld(t)
	var affected []QuestSnapshotEntry
	if s.advanceTalkObjectives(player, "fence", "default-fence", &affected) {
		t.Fatal("the greeting must not advance the talk objective")
	}
	if !s.advanceTalkObjectives(player, "fence", "quest-talk-permit", &affected) {
		t.Fatal("the quest talk advances the talk objective")
	}
	if qp, _ := s.playerQuest(player, "permit"); firstIncompleteStepIndex(qp) != 1 {
		t.Fatalf("the quest is on step %d, want 1", firstIncompleteStepIndex(qp))
	}
}

// A talk objective whose target skin has no quest talk shows nowhere and never
// completes.
func TestATalkWithNoBoundDialogueNeverCompletes(t *testing.T) {
	s, player, stall, _ := talkWorld(t)
	s.talkDialogs = map[questTalk]string{}
	ms := worldtest.Map(s.World)
	if codes := s.BotQuestCodes(player, stall, ms); len(codes) != 0 || s.BotHasActionableQuest(player, stall, ms) {
		t.Fatalf("codes %v: an unbound talk offers nothing", codes)
	}
	var affected []QuestSnapshotEntry
	if s.advanceTalkObjectives(player, "fence", "default-fence", &affected) {
		t.Fatal("no dialogue advances an unbound talk")
	}
}
