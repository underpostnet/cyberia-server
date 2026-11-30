# Graph Report - cyberia-server  (2026-11-28)

## Corpus Check
- 101 files · ~97,986 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 1437 nodes · 5245 edges · 96 communities (42 shown, 54 thin omitted)
- Extraction: 97% EXTRACTED · 3% INFERRED · 0% AMBIGUOUS · INFERRED: 133 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `0ff740be`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- types.go
- connection_guard.go
- EntityRow
- Client
- Content
- ObjectLayerState
- main.go
- .handleSkillCollisions
- origin.go
- parseInput
- ObjectLayer
- QuestProgress
- Brain
- .buildMapsFromInstance
- MapState
- Vitals
- metrics.go
- MetricsHandler
- time.Time
- PriorityQueue
- api/router.go
- Session
- GameServer
- grpc.go
- context.Context
- obstaclePushCell
- Mark
- hotreload.go
- context.Context
- Infof
- State
- Trade
- problem.go
- .exchanged
- Content
- ObjectLayer
- Effect
- .place
- Config
- Registry
- ComputedStats
- World
- Vec2
- SceneryClass
- Pipeline
- CapacityRule

## God Nodes (most connected - your core abstractions)
1. `Session` - 193 edges
2. `MapState` - 143 edges
3. `EntityID` - 129 edges
4. `Dispatcher` - 48 edges
5. `InputCommand` - 44 edges
6. `Pipeline` - 42 edges
7. `Warnf()` - 40 edges
8. `Vec2` - 39 edges
9. `ObjectLayerState` - 39 edges
10. `Infof()` - 39 edges

## Surprising Connections (you probably didn't know these)
- `NewAPIRouter()` --calls--> `DefaultCORSOrigins()`  [EXTRACTED]
  api/router.go → config/config.go
- `MetricsResponse` --references--> `SessionMode`  [EXTRACTED]
  api/metrics.go → game/net/accounts.go
- `MetricsHandler` --references--> `GameServer`  [EXTRACTED]
  api/metrics.go → game/net/server.go
- `NewMetricsHandler()` --references--> `GameServer`  [EXTRACTED]
  api/metrics.go → game/net/server.go
- `RouterOptions` --references--> `GameServer`  [EXTRACTED]
  api/router.go → game/net/server.go

## Import Cycles
- None detected.

## Communities (96 total, 54 thin omitted)

### Community 0 - "types.go"
Cohesion: 0.23
Nodes (9): QuestObjective, QuestStep, Dispatcher, inputResend, resumePayload, sessionEnd, travelTicket, AudioEvent (+1 more)

### Community 1 - "connection_guard.go"
Cohesion: 0.16
Nodes (15): NewContent(), DefaultConnectionLimits(), newConnectionGuard(), newInputLimiter(), newTokenBucket(), ResolveConnectionLimits(), UnlimitedConnectionLimits(), NewGameServer() (+7 more)

### Community 2 - "EntityRow"
Cohesion: 0.09
Nodes (9): BotStatusIcon(), Agent, Appearance, Mortal, ComponentMask, EntityRow, Motion, ObjectLayerMode (+1 more)

### Community 3 - "Client"
Cohesion: 0.10
Nodes (9): restEnvelope, Pack(), Unpack(), NewSocket(), Client, eventsPayload, Message, Metrics (+1 more)

### Community 4 - "Content"
Cohesion: 0.15
Nodes (9): EquipmentRulesConfig, LootRespawn, MarketBroker, questTalk, Content, durableQuest(), Quest, Objective (+1 more)

### Community 5 - "ObjectLayerState"
Cohesion: 0.08
Nodes (14): firstStack(), InventoryStack, ActivateOrAppendLayer(), getOrCreateItemOL(), buildLayer(), dropChance(), EntityTypeDefaultConfig, MatchesLiveItems() (+6 more)

### Community 6 - "main.go"
Cohesion: 0.10
Nodes (9): buildDigest(), main(), mountAtBasePath(), runUnderpostStatus(), serverID(), underpostStateSet(), SetBaseTypeURI(), StaticFileServer() (+1 more)

### Community 7 - ".handleSkillCollisions"
Cohesion: 0.11
Nodes (10): BehaviorCollectsLoot(), BehaviorIsImmortal(), BehaviorIsInert(), BehaviorIsProvider(), BehaviorIsStationary(), ActiveObjectLayerItemIDs(), ContributorSet(), RecordDamage() (+2 more)

### Community 9 - "parseInput"
Cohesion: 0.05
Nodes (26): Debit, EconomyRules, EconomyView, ItemPolicy, moveSet, OperationFees, Place, quote (+18 more)

### Community 10 - "ObjectLayer"
Cohesion: 0.13
Nodes (10): Item, Ledger, Render, ObjectLayer, ObjectLayerData, holdStacks(), labelSet(), validateObjectLayers() (+2 more)

### Community 11 - "QuestProgress"
Cohesion: 0.11
Nodes (12): QuestObjectiveProgress, QuestProgress, QuestStepProgress, botSpawnCell(), containsStr(), firstIncompleteStepIndex(), QuestSnapshotEntry, questComplete() (+4 more)

### Community 12 - "Brain"
Cohesion: 0.20
Nodes (7): LootAdmits(), LootConsumes(), sharesPrincipal(), Brain, LootCollection, LootOrigin, LootOutcome

### Community 13 - ".buildMapsFromInstance"
Cohesion: 0.37
Nodes (3): PlacedRespawnDuration(), entSize(), entTransform()

### Community 14 - "MapState"
Cohesion: 0.05
Nodes (17): wornLayers(), BehaviorIsSummon(), newOpID(), livingPlayer(), nearest(), release(), findPortalByCell(), RectsOverlap() (+9 more)

### Community 15 - "Vitals"
Cohesion: 0.08
Nodes (21): canConsume(), SnapshotCraft, HeldStack, PlayerStatusIcon(), ResourceStatusIcon(), SnapshotVault, baseEntity(), wholeStats() (+13 more)

### Community 16 - "metrics.go"
Cohesion: 0.17
Nodes (15): EntityMetrics, EntityTypeMetrics, HealthStatus, calculateWorkloadMetrics(), MetricsResponse, PersistenceMetrics, RuntimeMetrics, WebSocketServerMetrics (+7 more)

### Community 17 - "MetricsHandler"
Cohesion: 0.17
Nodes (5): DocsHandler, writeJSON(), MetricsHandler, livenessHandler(), clientIP()

### Community 18 - "time.Time"
Cohesion: 0.08
Nodes (8): FriendOp, Social, PlayerID, FriendBroker, chatBudget, Invite, invite, Party

### Community 20 - "api/router.go"
Cohesion: 0.18
Nodes (9): NewDocsHandler(), toJSONCompatible(), NewMetricsHandler(), Mount(), NewAPIRouter(), readinessHandlerFor(), RouterOptions, presentedKey() (+1 more)

### Community 21 - "Session"
Cohesion: 0.07
Nodes (13): quoteKind(), randomID(), shopBuyQuantity(), FreezePlayer(), ThawPlayer(), deliver(), Session, SendAck() (+5 more)

### Community 22 - "GameServer"
Cohesion: 0.12
Nodes (7): SessionMode, ParseSessionMode(), GameServer, Snapshot, Errorf(), runtimeCounters, Stats

### Community 23 - "grpc.go"
Cohesion: 0.17
Nodes (3): GRPCServer, jsonCodec, Request

### Community 24 - "context.Context"
Cohesion: 0.08
Nodes (13): DataSource, dispatch(), NewDispatcher(), NewGrpcClient(), protoToItemContent(), protoToObjectLayer(), GrpcClient, ManifestEntry (+5 more)

### Community 26 - "obstaclePushCell"
Cohesion: 0.13
Nodes (11): SummonLifetime(), getDirectionVector(), entityCenter(), face(), obstaclePushCell(), directionFromVector(), stepAlongPath(), ClampCellToGrid() (+3 more)

### Community 27 - "Mark"
Cohesion: 0.11
Nodes (10): Durability, Effect, LinkMember, Outcome, Mark, questsEqual(), State, sameGoods() (+2 more)

### Community 28 - "hotreload.go"
Cohesion: 0.20
Nodes (8): ListenGRPC(), Service, NewService(), Loop, StartLoop(), Mode, Reloader, Result

### Community 29 - "context.Context"
Cohesion: 0.08
Nodes (15): dialEngine(), friendFromProto(), launchCall(), NewPlayerClient(), pipelineError(), retryable(), worldDropsFromProto(), PlayerClient (+7 more)

### Community 30 - "Infof"
Cohesion: 0.05
Nodes (24): ActionCraftRecipe, ActionQuestDialogue, ActionShopItem, ActiveCraft, CyberiaAction, CyberiaQuest, QuestReward, actionCell() (+16 more)

### Community 31 - "State"
Cohesion: 0.10
Nodes (17): Goods, stackFromProto(), stacksFromProto(), stacksToProto(), stackToProto(), stateFromProto(), stateToProto(), bySlot() (+9 more)

### Community 32 - "Trade"
Cohesion: 0.12
Nodes (11): Trade, TradeItemView, TradeLine, TradeOfferView, TradeSide, TradeState, escrowGoods(), TradeView (+3 more)

### Community 33 - "problem.go"
Cohesion: 0.19
Nodes (12): BadRequest(), InternalServerError(), MethodNotAllowed(), NotFound(), ServiceUnavailable(), typeURI(), Write(), methodNotAllowedHandler() (+4 more)

### Community 34 - ".exchanged"
Cohesion: 0.31
Nodes (3): Stack, LayerQuantity(), RemoveLayerItem()

### Community 37 - "Content"
Cohesion: 0.07
Nodes (19): ActionMarket, linkedOp, MarketClaim, marketEligibility, marketItem, MarketListing, marketPayload, MarketProfile (+11 more)

### Community 38 - "ObjectLayer"
Cohesion: 0.12
Nodes (11): SkillsFromConfig(), SkillDefinition, ItemContent, ItemContentRefusal(), labelUnion(), distinct(), fetchWithRetry(), savedLabels() (+3 more)

### Community 42 - "Effect"
Cohesion: 0.24
Nodes (5): jointToProto(), marketOpToProto(), JointRequest, JointResult, MarketOp

### Community 43 - ".place"
Cohesion: 0.24
Nodes (4): AcquiredSession, Position, Warnf(), identity

### Community 44 - "Config"
Cohesion: 0.29
Nodes (11): Config, DefaultCORSOrigins(), getEnv(), getEnvIntPtr(), Load(), loadWSLimits(), normalizeBasePath(), parseBool() (+3 more)

### Community 46 - "Registry"
Cohesion: 0.15
Nodes (9): Registry, NewRegistry(), ReloadFunc, ReloadOutcome, ReloadRequest, Report, reportAnswer, Path() (+1 more)

### Community 48 - "ComputedStats"
Cohesion: 0.07
Nodes (20): EntityProgression, progressionEvent, StatBreakdown, Stats, xpRepeat, EconomyRulesFromProto(), itemPolicyFromProto(), aggregateStats() (+12 more)

### Community 52 - "World"
Cohesion: 0.38
Nodes (6): NewMapState(), NewPathfinder(), World, Map(), PlaceBot(), PlacePlayer()

### Community 54 - "Vec2"
Cohesion: 0.10
Nodes (11): SkillLogic, pathCrossesObstacle(), CheckAABBCollision(), heuristic(), reconstructPath(), Cell, DropLock, Transform (+3 more)

### Community 105 - "Pipeline"
Cohesion: 0.10
Nodes (14): classify(), Checkpoint, CommitRequest, CommitResult, Durability, Ended, Health, Pipeline (+6 more)

## Knowledge Gaps
- **54 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Session` connect `Session` to `types.go`, `Client`, `Content`, `ObjectLayerState`, `.handleSkillCollisions`, `parseInput`, `ObjectLayer`, `QuestProgress`, `Brain`, `MapState`, `Vitals`, `time.Time`, `GameServer`, `obstaclePushCell`, `Mark`, `Infof`, `State`, `Trade`, `.exchanged`, `Content`, `.place`, `ComputedStats`, `World`, `iter.Seq`, `Vec2`, `Pipeline`?**
  _High betweenness centrality (0.210) - this node is a cross-community bridge._
- **Should `EntityRow` be split into smaller, more focused modules?**
  _Cohesion score 0.09032258064516129 - nodes in this community are weakly interconnected._
- **Why does `EntityID` connect `MapState` to `types.go`, `EntityRow`, `Client`, `Content`, `.handleSkillCollisions`, `parseInput`, `QuestProgress`, `Brain`, `.buildMapsFromInstance`, `Vitals`, `Session`, `GameServer`, `obstaclePushCell`, `Infof`, `Trade`, `Content`, `ComputedStats`, `World`, `Vec2`?**
  _High betweenness centrality (0.078) - this node is a cross-community bridge._
- **Should `Client` be split into smaller, more focused modules?**
  _Cohesion score 0.09915966386554621 - nodes in this community are weakly interconnected._
- **Why does `MapState` connect `MapState` to `Trade`, `types.go`, `EntityRow`, `Content`, `.handleSkillCollisions`, `QuestProgress`, `Brain`, `.buildMapsFromInstance`, `Vitals`, `ComputedStats`, `World`, `Session`, `Vec2`, `GameServer`, `obstaclePushCell`, `Infof`?**
  _High betweenness centrality (0.050) - this node is a cross-community bridge._
- **Should `ObjectLayerState` be split into smaller, more focused modules?**
  _Cohesion score 0.07692307692307693 - nodes in this community are weakly interconnected._
- **Should `main.go` be split into smaller, more focused modules?**
  _Cohesion score 0.10461538461538461 - nodes in this community are weakly interconnected._