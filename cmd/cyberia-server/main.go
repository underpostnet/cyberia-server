package main

import (
	"context"
	"crypto/sha256"
	"encoding/hex"
	"errors"
	"flag"
	"io"
	"net"
	"net/http"
	"os"
	"os/exec"
	"os/signal"
	"runtime/debug"
	"syscall"
	"time"

	api "cyberia-server/api"
	"cyberia-server/config"
	"cyberia-server/engine_client"
	gamenet "cyberia-server/game/net"
	"cyberia-server/hotreload"
	"cyberia-server/httpserver"
	"cyberia-server/httpserver/problem"
	"cyberia-server/logx"

	"github.com/go-chi/chi/v5"
	"github.com/google/uuid"
	"github.com/joho/godotenv"
)

// underpostStateSet writes one key into the `state` domain's container state store.
//
// The state store, never the host configuration store: container status is per-container and
// resets with the container, while host configuration is node-scoped and survives. The deploy
// monitor reads back from this same store.
func underpostStateSet(key, value string) {
	cmd := exec.Command("underpost", "state", "set", key, value)
	if out, err := cmd.CombinedOutput(); err != nil {
		logx.Warnf("[status] underpost state set %s %s: %v\n%s", key, value, err, out)
	}
}

// runUnderpostStatus publishes a lifecycle transition.
//   - container-status is the dynamic runtime-status, set on every transition
//     (success or error) so the deploy monitor can detect failure.
//   - start-container-status is the insulated readiness marker, set only once the
//     server is running, so a later fault can never clear pod readiness.
func runUnderpostStatus(containerID, status string) {
	if containerID == "" {
		return
	}
	value := "error"
	if status != "error" {
		value = containerID + "-" + status
	}
	underpostStateSet("container-status", value)
	if status == "running-deployment" {
		underpostStateSet("start-container-status", value)
	}
}

// sessionFlushBudget is the part of the drain the final commits of the ended
// sessions may take.
const sessionFlushBudget = 5 * time.Second

// serverID names this process to the engine: the host name and a random
// suffix, so a restart is a new server.
func serverID() string {
	host, err := os.Hostname()
	if err != nil {
		host = "cyberia-server"
	}
	return host + "-" + uuid.NewString()[:8]
}

// buildDigest names the binary this process runs: replicas of one build share
// it. Empty when the binary cannot be read.
func buildDigest() string {
	path, err := os.Executable()
	if err != nil {
		return ""
	}
	binary, err := os.Open(path)
	if err != nil {
		return ""
	}
	defer binary.Close()
	sum := sha256.New()
	if _, err := io.Copy(sum, binary); err != nil {
		return ""
	}
	return hex.EncodeToString(sum.Sum(nil)[:8])
}

// mountAtBasePath preserves the public variant path all the way to the runtime.
// chi strips the mount prefix before dispatching, so the application router can
// keep canonical internal routes such as /ws and /api while directly consuming
// public endpoints such as /FOREST/ws and /FOREST/api. The root mount on a
// non-root instance is a rollout compatibility alias: a new pod can first serve
// traffic from a legacy prefix-stripping proxy, then keep serving when that
// rewrite is removed. The public router still selects this pod by its base path.
func mountAtBasePath(root chi.Router, basePath string, handler http.Handler) {
	if basePath == "/" {
		root.Mount("/", handler)
		return
	}
	root.Mount(basePath, handler)
	root.Mount("/", handler)
}

func main() {
	// serve-static gates the dashboard: httpserver's static file server only
	// mounts when true, so a missing/broken dashboard build never blocks startup.
	serveStatic := flag.Bool("serve-static", true, "serve the static dashboard via httpserver")

	// The Data Server endpoints. Both are required and const for the process
	// lifetime; there is no environment fallback.
	dataServerURL := flag.String("data-server-url", "", "Data Server REST origin, e.g. https://www.cyberiaonline.com")
	dataServerGRPC := flag.String("data-server-grpc", "", "Data Server gRPC endpoint, e.g. localhost:50051")
	flag.Parse()

	// Load .env from CWD (project root) if present. Does not override
	// already-set env vars. Absence is fine — env vars may be set directly.
	if err := godotenv.Load("../../.env"); err != nil {
		logx.Infof("No .env file; relying on environment variables.")
	}

	// Centralized leveled JSON logging — resolves LOG_LEVEL / APP_ENV. Must run
	// before any goroutine logs so the level is in effect everywhere.
	logx.Init()

	// The Go runtime parses GOMEMLIMIT from the environment at startup; set it
	// in the K8s manifest to ~90% of the pod memory limit so the GC runs
	// aggressively before the cgroup OOM-kills the pod. SetMemoryLimit(-1) reads
	// the active soft limit without changing it, for ops visibility.
	logx.Infof("GC soft memory limit (GOMEMLIMIT) = %d bytes (math.MaxInt64 ⇒ unset)", debug.SetMemoryLimit(-1))

	// All configuration is resolved here, once.
	cfg, err := config.Load(*dataServerURL, *dataServerGRPC)
	if err != nil {
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("config: %v", err)
		os.Exit(1)
	}

	// Core game server
	s := gamenet.NewGameServer()
	id := serverID()
	build := buildDigest()
	s.SetBuild(build)

	limits := gamenet.ResolveConnectionLimits(gamenet.ConnectionLimitOverrides{
		DisableAll:          cfg.WSLimits.DisableAll,
		MaxConnections:      cfg.WSLimits.MaxConnections,
		MaxConnectionsPerIP: cfg.WSLimits.MaxConnectionsPerIP,
		ConnectRatePerIP:    cfg.WSLimits.ConnectRatePerIP,
		ConnectBurstPerIP:   cfg.WSLimits.ConnectBurstPerIP,
		MessageRate:         cfg.WSLimits.MessageRate,
		MessageBurst:        cfg.WSLimits.MessageBurst,
		MaxStrikes:          cfg.WSLimits.MaxStrikes,
	})
	s.SetConnectionLimits(limits)
	logx.Infof("[GameServer] ws limits: %s", limits.Describe())
	s.SetAllowedOrigins(cfg.CORSAllowedOrigins)
	s.SetAuthTimeout(cfg.AuthTimeout)

	// ── Data loading: engine_client dispatcher (gRPC primary, REST fallback) ──
	// Every Data Server call tries gRPC first and retries over the REST boot
	// endpoints at --data-server-url (same payloads). The server exits when
	// the load fails on both transports — no fallback world is generated.
	ds, err := engine_client.NewDispatcher(cfg.DataServerGRPC, cfg.DataServerURL)
	if err != nil {
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("Data Server transport required: %v", err)
		os.Exit(1)
	}
	defer ds.Close()
	s.SetContentSource(ds)

	// Account mode: launch tickets, leases and commits go to the engine player
	// service over gRPC.
	if mode, _ := gamenet.ParseSessionMode(cfg.SessionMode); mode == gamenet.SessionAccount {
		players, err := engine_client.NewPlayerClient(cfg.DataServerGRPC, cfg.ServerAPIKey)
		if err != nil {
			runUnderpostStatus(cfg.ContainerDeployID, "error")
			logx.Errorf("account mode needs the engine player service: %v", err)
			os.Exit(1)
		}
		defer players.Close()
		s.EnableAccounts(players, players, id)
	}
	logx.Infof("[GameServer] session mode: %s", s.Mode())

	wb := engine_client.NewWorldBuilder(ds, s)
	s.FollowRelease(wb.ReleaseID)
	wb.InstanceCode = cfg.InstanceCode
	ctx, cancel := context.WithTimeout(context.Background(), 5*time.Minute)
	if err := wb.LoadAll(ctx); err != nil {
		cancel()
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("Data Server world load failed: %v — the Data Server must run before cyberia-server starts.", err)
		os.Exit(1)
	}
	if err := s.RestoreWorldDrops(ctx); err != nil {
		cancel()
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("world drops restore failed: %v", err)
		os.Exit(1)
	}
	cancel()

	// On-demand hot-reload trigger (engine-cyberia -> this server). Serves a
	// gRPC control service and a REST fallback; both require
	// CYBERIA_SERVER_API_KEY, and an unset key disables them.
	hotReload := hotreload.NewService(wb, cfg.ServerAPIKey, cfg.InstanceCode)
	if hrGRPC, err := hotreload.ListenGRPC(hotReload, cfg.HotReloadGRPCAddress); err != nil {
		logx.Warnf("[HotReload] gRPC control service unavailable: %v (REST fallback still served)", err)
	} else if hrGRPC != nil {
		defer hrGRPC.Stop()
	}

	// Passive reload polling (ENGINE_GRPC_RELOAD_INTERVAL_SEC, 0 = disabled).
	// Shares the trigger's single-flight core, so a scheduled reload can never
	// race one triggered from engine-cyberia.
	defer hotreload.StartLoop(hotReload, cfg.GRPCReloadInterval).Stop()

	go s.Run()

	app := chi.NewRouter()

	// Static dir is relative to the project root (cwd). Missing dir/index.html
	// degrades to 503 for dashboard routes instead of blocking startup.
	if *serveStatic {
		logx.Infof("Serving static assets from %s", cfg.StaticDir)
		app.Handle("/*", httpserver.StaticFileServer(cfg.StaticDir, "/index.html", cfg.BasePath))
	} else {
		logx.Infof("Static dashboard disabled (-serve-static=false)")
	}

	// Override the RFC 9457 problem.type base URI when set; otherwise the
	// package keeps its dev default.
	if cfg.ProblemBaseURI != "" {
		problem.SetBaseTypeURI(cfg.ProblemBaseURI)
	}

	// Mount REST API under /api. Options drive CORS allow-list, instance
	// labelling in metric responses, and request timeout.
	api.Mount(app, api.RouterOptions{
		GameServer:     s,
		InstanceCode:   cfg.InstanceCode,
		AllowedOrigins: cfg.CORSAllowedOrigins,
		HotReload:      hotReload,
	})
	// Keep websocket endpoint
	app.HandleFunc("/ws", s.HandleConnections)

	r := chi.NewRouter()
	mountAtBasePath(r, cfg.BasePath, app)

	srv := &http.Server{
		Addr:    ":" + cfg.ServerPort,
		Handler: r,
	}

	logx.Infof("Server started on :%s%s", cfg.ServerPort, cfg.BasePath)

	// Bind the TCP port first so we can signal "running" before entering
	// the accept loop. A failed bind immediately signals "error" and exits.
	ln, listenErr := net.Listen("tcp", ":"+cfg.ServerPort)
	if listenErr != nil {
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("listen: %v", listenErr)
		os.Exit(1)
	}
	runUnderpostStatus(cfg.ContainerDeployID, "running-deployment")

	// Report to the Data Server registry: this process serves the world at its public URL.
	registry := engine_client.NewRegistry(cfg.DataServerURL, cfg.ServerAPIKey, engine_client.Report{
		ServerID:     id,
		URL:          cfg.PublicURL,
		InstanceCode: cfg.InstanceCode,
		Name:         wb.InstanceName(),
		Build:        build,
	})
	registry.FollowRelease(wb.ReleaseID)
	registry.FollowWorld(wb.Version)
	registry.OnReload(func(ctx context.Context, mode string) error {
		ctx, cancel := context.WithTimeout(ctx, hotreload.LoopTimeout)
		defer cancel()
		_, err := hotReload.RunRequested(ctx, hotreload.Mode(mode))
		if errors.Is(err, hotreload.ErrBusy) {
			return engine_client.ErrReloadBusy
		}
		return err
	})
	registry.Start()

	// SIGTERM drains: no new session, the registry stops offering this process,
	// connected players get until DrainTimeout, then the server closes.
	stop := make(chan os.Signal, 1)
	signal.Notify(stop, syscall.SIGTERM, os.Interrupt)
	go func() {
		<-stop
		s.BeginDrain()
		runUnderpostStatus(cfg.ContainerDeployID, "draining-deployment")
		if err := registry.Drain(context.Background()); err != nil {
			logx.Warnf("[Drain] registry report failed: %v", err)
		}
		drainCtx, cancel := context.WithTimeout(context.Background(), max(cfg.DrainTimeout-sessionFlushBudget, 0))
		remaining := s.WaitDrained(drainCtx, time.Second)
		cancel()
		flushCtx, cancelFlush := context.WithTimeout(context.Background(), sessionFlushBudget)
		unsaved := s.EndAllSessions(flushCtx)
		cancelFlush()
		logx.Infof("[Drain] ended %d session(s); %d final state(s) not saved", remaining, unsaved)
		shutdownCtx, cancelShutdown := context.WithTimeout(context.Background(), 5*time.Second)
		defer cancelShutdown()
		if err := srv.Shutdown(shutdownCtx); err != nil {
			logx.Warnf("[Drain] shutdown: %v", err)
		}
	}()

	if err := srv.Serve(ln); err != nil && err != http.ErrServerClosed {
		runUnderpostStatus(cfg.ContainerDeployID, "error")
		logx.Errorf("serve: %v", err)
		os.Exit(1)
	}
}
