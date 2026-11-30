package engine_client

import (
	"context"
	"encoding/json"
	"errors"
	"net/http"
	"net/http/httptest"
	"sync"
	"testing"
	"time"
)

// registryRecorder is the engine registry route: it keeps every report it takes.
type registryRecorder struct {
	mu      sync.Mutex
	reports []Report
	keys    []string
}

func (r *registryRecorder) ServeHTTP(w http.ResponseWriter, req *http.Request) {
	var report Report
	json.NewDecoder(req.Body).Decode(&report)
	r.mu.Lock()
	r.reports = append(r.reports, report)
	r.keys = append(r.keys, req.Header.Get("X-Cyberia-Server-Api-Key"))
	r.mu.Unlock()
	w.WriteHeader(http.StatusOK)
}

func (r *registryRecorder) snapshot() []Report {
	r.mu.Lock()
	defer r.mu.Unlock()
	return append([]Report(nil), r.reports...)
}

func TestARegistryReportsReadyThenDrainingWithRisingSequences(t *testing.T) {
	recorder := &registryRecorder{}
	engine := httptest.NewServer(recorder)
	defer engine.Close()

	registry := NewRegistry(engine.URL, "key-1", Report{
		ServerID: "pod-a-1234", URL: "https://server.example.com/test", InstanceCode: "test", Name: "Test World",
		Build: "0123456789abcdef",
	})
	release := "r1"
	var releaseMu sync.Mutex
	registry.FollowRelease(func() string {
		releaseMu.Lock()
		defer releaseMu.Unlock()
		return release
	})
	registry.Start()
	deadline := time.Now().Add(2 * time.Second)
	for len(recorder.snapshot()) == 0 && time.Now().Before(deadline) {
		time.Sleep(10 * time.Millisecond)
	}
	releaseMu.Lock()
	release = "r2"
	releaseMu.Unlock()
	if err := registry.Drain(context.Background()); err != nil {
		t.Fatal(err)
	}
	reports := recorder.snapshot()
	if len(reports) < 2 {
		t.Fatalf("reports = %+v, want a ready report then a draining one", reports)
	}
	first, last := reports[0], reports[len(reports)-1]
	if first.State != StateReady || first.Seq != 1 || first.ServerID != "pod-a-1234" || first.URL != "https://server.example.com/test" {
		t.Fatalf("first report = %+v", first)
	}
	if last.State != StateDraining || last.Seq <= first.Seq {
		t.Fatalf("the draining report carries a higher sequence: %+v", last)
	}
	if first.Build != "0123456789abcdef" || first.ReleaseID != "r1" || last.ReleaseID != "r2" {
		t.Fatalf("every report names the build and the release served at that moment: %+v %+v", first, last)
	}
	for _, key := range recorder.keys {
		if key != "key-1" {
			t.Fatalf("every report carries the server key, got %q", key)
		}
	}
	time.Sleep(50 * time.Millisecond)
	if after := recorder.snapshot(); len(after) != len(reports) {
		t.Fatal("no ready report follows the draining one")
	}
}

func TestARegistryWithoutPublicURLOrKeyStaysOffTheList(t *testing.T) {
	recorder := &registryRecorder{}
	engine := httptest.NewServer(recorder)
	defer engine.Close()
	for _, registry := range []*Registry{
		NewRegistry(engine.URL, "key-1", Report{ServerID: "pod", InstanceCode: "test"}),
		NewRegistry(engine.URL, "", Report{ServerID: "pod", URL: "https://server.example.com", InstanceCode: "test"}),
	} {
		registry.Start()
		if err := registry.Drain(context.Background()); err != nil {
			t.Fatal(err)
		}
	}
	time.Sleep(50 * time.Millisecond)
	if n := len(recorder.snapshot()); n != 0 {
		t.Fatalf("reports = %d, want 0", n)
	}
}

// reloadingEngine is the engine registry route that asks one reload of the process until a report
// names it as run.
type reloadingEngine struct {
	registryRecorder
	request ReloadRequest
}

func (e *reloadingEngine) ServeHTTP(w http.ResponseWriter, req *http.Request) {
	var report Report
	json.NewDecoder(req.Body).Decode(&report)
	e.mu.Lock()
	e.reports = append(e.reports, report)
	answer := map[string]any{"status": "success", "data": map[string]any{"reload": nil}}
	if report.Reloaded == nil || report.Reloaded.ID != e.request.ID {
		answer["data"] = map[string]any{"reload": e.request}
	}
	e.mu.Unlock()
	w.WriteHeader(http.StatusOK)
	json.NewEncoder(w).Encode(answer)
}

// waitFor polls the reports until one holds, or fails the test.
func waitFor(t *testing.T, recorder *registryRecorder, holds func(Report) bool) Report {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for time.Now().Before(deadline) {
		for _, report := range recorder.snapshot() {
			if holds(report) {
				return report
			}
		}
		time.Sleep(10 * time.Millisecond)
	}
	t.Fatalf("no report holds; reports = %+v", recorder.snapshot())
	return Report{}
}

func TestARegistryRunsEachReloadRequestOnceAndReportsTheWorldItLoaded(t *testing.T) {
	engine := &reloadingEngine{request: ReloadRequest{ID: "publication-1:1", Mode: "full"}}
	server := httptest.NewServer(engine)
	defer server.Close()

	var mu sync.Mutex
	version, runs := "v1", 0
	registry := NewRegistry(server.URL, "key-1", Report{ServerID: "pod-a", URL: "https://server.example.com", InstanceCode: "test"})
	registry.FollowWorld(func() string {
		mu.Lock()
		defer mu.Unlock()
		return version
	})
	registry.OnReload(func(ctx context.Context, mode string) error {
		mu.Lock()
		defer mu.Unlock()
		runs++
		if mode != "full" {
			t.Errorf("mode = %q, want full", mode)
		}
		version = "v2"
		return nil
	})
	registry.Start()
	defer registry.Drain(context.Background())

	first := waitFor(t, &engine.registryRecorder, func(Report) bool { return true })
	if first.WorldVersion != "v1" || first.Reloaded != nil {
		t.Fatalf("the first report names the world it loaded and no reload: %+v", first)
	}
	after := waitFor(t, &engine.registryRecorder, func(report Report) bool { return report.Reloaded != nil })
	if after.WorldVersion != "v2" || !after.Reloaded.OK || after.Reloaded.ID != "publication-1:1" {
		t.Fatalf("the report after the reload names the new world and the request it ran: %+v", after)
	}
	if after.Seq <= first.Seq {
		t.Fatalf("the report after the reload carries a higher sequence: %+v", after)
	}
	time.Sleep(50 * time.Millisecond)
	mu.Lock()
	defer mu.Unlock()
	if runs != 1 {
		t.Fatalf("runs = %d: a request runs once", runs)
	}
}

func TestARegistryReportsAFailedReloadAndRetriesABusyOne(t *testing.T) {
	engine := &reloadingEngine{request: ReloadRequest{ID: "publication-1:2", Mode: "full"}}
	server := httptest.NewServer(engine)
	defer server.Close()

	var mu sync.Mutex
	calls := 0
	registry := NewRegistry(server.URL, "key-1", Report{ServerID: "pod-b", URL: "https://server.example.com", InstanceCode: "test"})
	registry.OnReload(func(ctx context.Context, mode string) error {
		mu.Lock()
		defer mu.Unlock()
		calls++
		if calls == 1 {
			return ErrReloadBusy
		}
		return errors.New("engine unreachable")
	})
	registry.Start()
	defer registry.Drain(context.Background())

	if first := waitFor(t, &engine.registryRecorder, func(Report) bool { return true }); first.Reloaded != nil {
		t.Fatalf("a busy reload reports nothing: %+v", first)
	}
	registry.handle(&engine.request)
	failed := waitFor(t, &engine.registryRecorder, func(report Report) bool { return report.Reloaded != nil })
	if failed.Reloaded.OK || failed.Reloaded.Message != "engine unreachable" || failed.Reloaded.ID != "publication-1:2" {
		t.Fatalf("a failed reload reports its error under the request id: %+v", failed.Reloaded)
	}
}
