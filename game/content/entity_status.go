// Package content — entity_status.go
//
// Entity Status Indicator (ESI) system — the server-authoritative module that
// computes the overhead status icon for every entity in the AOI each tick.
//
// ── Industry context ─────────────────────────────────────────────────────
// Overhead status indicators are the standard MMORPG mechanism for conveying
// entity aggro state, mood, and special status without requiring the client
// to inspect multiple fields.  The server decides the icon once per AOI
// frame; the client renders it blindly.
//
// ── Protocol ─────────────────────────────────────────────────────────────
// The status icon is a single u8 appended after `effective_level` in the
// AOI snapshot for players, bots, resources, and self-player. Values
// 0–7 are defined below; 8–255 are reserved for future states (quest,
// charmed, feared, trading, AFK, …) — no protocol version bump required.
//
// ── Status Icon ID Constants ─────────────────────────────────────────────
// MUST stay in sync with the C client constants in entity_status.h.
package content

import "cyberia-server/game/world"

// Presence status IDs (0–7) — the single, mutually-exclusive lifecycle icon
// stamped into the AOI `statusIcon` u8 for every entity.
const (
	StatusNone              uint8 = 0 // No icon (skill/coin bots, world objects)
	StatusPassive           uint8 = 1 // Passive bot (no weapon)
	StatusHostile           uint8 = 2 // Hostile bot (has weapon, aggro indicator)
	StatusFrozen            uint8 = 3 // Player in FrozenInteractionState (modal)
	StatusPlayer            uint8 = 4 // Normal player (alive, not frozen)
	StatusDead              uint8 = 5 // Entity is dead / respawning
	StatusResource          uint8 = 6 // Resource entity — static, exploitable
	StatusResourceExtracted uint8 = 7 // Resource entity depleted / extracted
)

// Capability icon IDs (8+) — NOT presence states. They are conveyed per entity
// as the `flags` bitmask of the self `interaction` row and rendered by the client as overlay
// icons alongside the presence icon. The IDs are the client presentation-table
// keys (STATUS_ICONS / STATUS_ICONS_PRESENTATION) the client resolves to an icon.
const (
	StatusActionProvider uint8 = 8 // bot has a pending action-talk-quest for the viewing player
	StatusQuestProvider  uint8 = 9 // bot has an ACTIONABLE quest for the viewing player (acceptable or advanceable — never completed feedback)
)

// Presence status for portal entities. Portal entities always — and only — carry
// one of these presence icons, stamped into the AOI statusIcon u8 like the
// lifecycle states above:
//
//	StatusPortal       — fixed target: client shows 'transport' + "<map> <x>,<y>".
//	StatusPortalRandom — random target (inter/intra-random, targetCell -1,-1):
//	                     client shows 'transport-random' + "<map>" (no cell).
const (
	StatusPortal       uint8 = 10
	StatusPortalRandom uint8 = 11
)

// Interaction capability bits — an entity may carry several at once. Bit
// positions pair with the capability icon IDs above (bit i ↔ icon 8+i). The
// quest bit also enables the interact-modal Quest tab; the action bit drives the
// overlay icon and the quest-framed dialogue (it has no tab — the player advances
// the talk-quest by tapping the modal dialogue).
const (
	InteractionFlagAction uint8 = 1 << 0 // ↔ StatusActionProvider
	InteractionFlagQuest  uint8 = 1 << 1 // ↔ StatusQuestProvider
	// InteractionFlagLootEligible marks a BehaviorDrop token the viewing player
	// may collect (its collection policy admits the viewer). Personal per viewer; no overhead icon —
	// the client colors the drop's particles by it (gold vs gray).
	InteractionFlagLootEligible uint8 = 1 << 2
	// InteractionFlagPartyInvite marks another player the viewer may invite to its party now.
	InteractionFlagPartyInvite uint8 = 1 << 3
	// InteractionFlagPartyMember marks another member of the viewer's party.
	InteractionFlagPartyMember uint8 = 1 << 5
	// InteractionFlagGrouped marks a player in a party the viewer is not in. It
	// names no party and no member.
	InteractionFlagGrouped uint8 = 1 << 6
	// InteractionFlagFriend marks an accepted friend of the viewer.
	InteractionFlagFriend uint8 = 1 << 7
)

// PlayerStatusIcon computes the overhead status icon for a player.
//
// Priority chain (highest → lowest):
//  1. Dead/respawning → StatusDead
//  2. Frozen (modal)  → StatusFrozen
//  3. Alive           → StatusPlayer
func PlayerStatusIcon(p *world.Session, v *world.Vitals) uint8 {
	if v.Ghost() {
		return StatusDead
	}
	if p.Frozen {
		return StatusFrozen
	}
	return StatusPlayer
}

// BotStatusIcon computes the overhead status icon for a bot.
//
// Priority chain:
//  1. Skill/coin bot  → StatusNone (no overhead icon for projectiles)
//  2. Dead/respawning → StatusDead
//  3. Hostile, or the clone of a bot → StatusHostile
//  4. Default, the clone of a player included → StatusPassive
func BotStatusIcon(a *world.Agent, v *world.Vitals) uint8 {
	if a.Behavior == BehaviorSkill || a.Behavior == BehaviorCoin || a.Behavior == BehaviorDrop {
		return StatusNone
	}
	if v.Ghost() {
		return StatusDead
	}
	if a.Behavior == BehaviorHostile || (a.Behavior == BehaviorClone && a.OwnerID == 0) {
		return StatusHostile
	}
	return StatusPassive
}

// ResourceStatusIcon computes the overhead status icon for a resource entity.
//
// Priority chain:
//  1. Dead/destroyed  → StatusResourceExtracted
//  2. Alive           → StatusResource
func ResourceStatusIcon(v *world.Vitals) uint8 {
	if v.Ghost() {
		return StatusResourceExtracted
	}
	return StatusResource
}
