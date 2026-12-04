package robotiq

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"math"
	"net"
	"os"
	"strconv"
	"strings"
	"sync"
	"testing"
	"time"

	"go.uber.org/goleak"
	"go.uber.org/zap/zapcore"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/resource"
	"go.viam.com/test"
)

const (
	fakeOpenStop   = 3
	fakeClosedStop = 227
)

// fakeRobotiq speaks the URCap socket text protocol the module uses and simulates jaw travel.
type fakeRobotiq struct {
	mu       sync.Mutex
	pos      int
	target   int
	gto      bool
	step     int
	obstacle int
	silent   bool
	jump     bool
	held     chan struct{}
	release  chan struct{}
	sets     []string
	requests []string
}

func newFakeRobotiq(t *testing.T, pos, step int) (*fakeRobotiq, net.Conn) {
	t.Helper()
	f := &fakeRobotiq{pos: pos, target: pos, gto: true, step: step, obstacle: -1}
	client, server := net.Pipe()
	done := make(chan struct{})
	var wg sync.WaitGroup
	wg.Add(2)
	go func() {
		defer wg.Done()
		f.serve(server)
	}()
	go func() {
		defer wg.Done()
		ticker := time.NewTicker(5 * time.Millisecond)
		defer ticker.Stop()
		for {
			select {
			case <-done:
				return
			case <-ticker.C:
				f.tick()
			}
		}
	}()
	t.Cleanup(func() {
		close(done)
		client.Close()
		server.Close()
		wg.Wait()
	})
	return f, client
}

func (f *fakeRobotiq) limit() (int, int) {
	lo, hi := fakeOpenStop, fakeClosedStop
	if f.obstacle >= 0 {
		hi = f.obstacle
	}
	return lo, hi
}

func (f *fakeRobotiq) tick() {
	f.mu.Lock()
	defer f.mu.Unlock()
	if !f.gto {
		return
	}
	lo, hi := f.limit()
	goal := max(lo, min(hi, f.target))
	switch {
	case f.pos < goal:
		f.pos = min(goal, f.pos+f.step)
	case f.pos > goal:
		f.pos = max(goal, f.pos-f.step)
	}
}

func (f *fakeRobotiq) serve(conn net.Conn) {
	r := bufio.NewReader(conn)
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		req := strings.TrimSpace(line)
		res := f.handle(req)
		f.mu.Lock()
		silent := f.silent
		held, release := f.held, f.release
		if req == "GET POS" && held != nil {
			f.held = nil
		}
		f.mu.Unlock()
		if silent {
			continue
		}
		if req == "GET POS" && held != nil {
			close(held)
			<-release
		}
		if _, err := conn.Write([]byte(res + "\n")); err != nil {
			return
		}
	}
}

func (f *fakeRobotiq) handle(line string) string {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.requests = append(f.requests, line)
	fields := strings.Fields(line)
	if len(fields) == 2 && fields[0] == "GET" {
		switch fields[1] {
		case "POS":
			res := fmt.Sprintf("POS %d", f.pos)
			if f.jump {
				lo, hi := f.limit()
				f.pos = max(lo, min(hi, f.target))
			}
			return res
		case "GTO":
			if f.gto {
				return "GTO 1"
			}
			return "GTO 0"
		case "OBJ":
			lo, hi := f.limit()
			goal := max(lo, min(hi, f.target))
			status := 3
			switch {
			case !f.gto || f.pos != goal:
				status = 0
			case f.obstacle >= 0 && f.pos == f.obstacle && f.target > f.obstacle:
				status = 2
			}
			return fmt.Sprintf("OBJ %d", status)
		}
		return "?"
	}
	if len(fields) < 3 || fields[0] != "SET" || len(fields)%2 != 1 {
		return "?"
	}
	for i := 1; i < len(fields); i += 2 {
		v, err := strconv.Atoi(fields[i+1])
		if err != nil {
			return "?"
		}
		f.sets = append(f.sets, fields[i]+" "+fields[i+1])
		switch fields[i] {
		case "POS":
			f.target = v
		case "GTO":
			f.gto = v == 1
		}
	}
	return "ack"
}

type fakeState struct {
	pos      int
	target   int
	gto      bool
	sets     []string
	requests []string
}

func (f *fakeRobotiq) state() fakeState {
	f.mu.Lock()
	defer f.mu.Unlock()
	return fakeState{
		pos:      f.pos,
		target:   f.target,
		gto:      f.gto,
		sets:     append([]string(nil), f.sets...),
		requests: append([]string(nil), f.requests...),
	}
}

func (f *fakeRobotiq) set(fn func(f *fakeRobotiq)) {
	f.mu.Lock()
	defer f.mu.Unlock()
	fn(f)
}

func newTestGripper(conn net.Conn, logger logging.Logger) *robotiqGripper {
	return &robotiqGripper{
		Named:           resource.NewName(gripper.API, "test").AsNamed(),
		conn:            conn,
		exchangeTimeout: exchangeTimeout,
		openLimit:       strconv.Itoa(fakeOpenStop),
		closeLimit:      strconv.Itoa(fakeClosedStop),
		calibrated:      true,
		logger:          logger,
		opMgr:           operation.NewSingleOperationManager(),
	}
}

func waitForMotionFromOpen(t *testing.T, f *fakeRobotiq) {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for time.Now().Before(deadline) {
		if f.state().pos != fakeOpenStop {
			return
		}
		time.Sleep(5 * time.Millisecond)
	}
	t.Fatal("jaw never started moving")
}

func TestCalibratedMapping(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	g.calibrated = false
	g.openLimit, g.closeLimit = "0", "255"

	test.That(t, g.Calibrate(ctx), test.ShouldBeNil)
	test.That(t, g.openLimit, test.ShouldEqual, strconv.Itoa(fakeOpenStop))
	test.That(t, g.closeLimit, test.ShouldEqual, strconv.Itoa(fakeClosedStop))

	for _, tc := range []struct {
		percent float64
		want    int
	}{
		{0, fakeClosedStop},
		{0.5, 115},
		{1, fakeOpenStop},
	} {
		test.That(t, g.SetPercentOpen(ctx, tc.percent, nil), test.ShouldBeNil)
		st := f.state()
		test.That(t, st.target, test.ShouldEqual, tc.want)
		test.That(t, st.pos, test.ShouldEqual, tc.want)
	}

	test.That(t, g.Open(ctx, nil), test.ShouldBeNil)
	test.That(t, f.state().target, test.ShouldEqual, fakeOpenStop)
	_, err := g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f.state().target, test.ShouldEqual, fakeClosedStop)
}

func TestPercentOpenRoundTrip(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	for _, p := range []float64{0, 0.25, 0.5, 0.8, 1} {
		test.That(t, g.SetPercentOpen(ctx, p, nil), test.ShouldBeNil)
		got, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldAlmostEqual, p, 1.0/(fakeClosedStop-fakeOpenStop))
	}

	f.set(func(f *fakeRobotiq) { f.gto = false; f.pos = 0 })
	got, err := g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldEqual, 1.0)

	f.set(func(f *fakeRobotiq) { f.pos = 255 })
	got, err = g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got, test.ShouldEqual, 0.0)
}

func TestSetPercentOpenRange(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1), math.Inf(-1)} {
		err := g.SetPercentOpen(ctx, p, nil)
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "between 0.0 and 1.0")
	}
	test.That(t, f.state().sets, test.ShouldBeEmpty)
}

func TestUncalibrated(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	g.calibrated = false
	err := g.SetPercentOpen(ctx, 0.5, nil)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "not calibrated")
	_, err = g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "not calibrated")

	g.calibrated = true
	g.openLimit, g.closeLimit = "120", "120"
	err = g.SetPercentOpen(ctx, 0.5, nil)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "both 120")
	_, err = g.PercentOpen(ctx, nil)
	test.That(t, err, test.ShouldNotBeNil)

	test.That(t, f.state().sets, test.ShouldBeEmpty)
}

func TestStallOnObjectEndsWithoutError(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 50)
	f.set(func(f *fakeRobotiq) { f.obstacle = 150 })
	g := newTestGripper(conn, logging.NewTestLogger(t))

	test.That(t, g.SetPercentOpen(ctx, 0, nil), test.ShouldBeNil)
	test.That(t, f.state().pos, test.ShouldEqual, 150)
}

func TestStopCancelsMove(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)

	test.That(t, g.Stop(ctx, nil), test.ShouldBeNil)
	select {
	case err := <-errCh:
		test.That(t, err, test.ShouldBeError, context.Canceled)
	case <-time.After(300 * time.Millisecond):
		t.Fatal("move did not return after Stop")
	}
	moving, err := g.IsMoving(ctx)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, moving, test.ShouldBeFalse)

	stopped := f.state()
	test.That(t, stopped.gto, test.ShouldBeFalse)
	time.Sleep(50 * time.Millisecond)
	test.That(t, f.state().pos, test.ShouldEqual, stopped.pos)
	test.That(t, stopped.pos, test.ShouldBeLessThan, fakeClosedStop)

	f.set(func(f *fakeRobotiq) { f.step = 50 })
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	st := f.state()
	test.That(t, st.gto, test.ShouldBeTrue)
	test.That(t, st.pos, test.ShouldEqual, fakeOpenStop)
}

func TestNewMoveSupersedesInFlightMove(t *testing.T) {
	for _, tc := range []struct {
		name   string
		first  func(ctx context.Context, g *robotiqGripper) error
		second func(ctx context.Context, g *robotiqGripper) error
	}{
		{
			name:   "SetPercentOpen then SetPercentOpen",
			first:  func(ctx context.Context, g *robotiqGripper) error { return g.SetPercentOpen(ctx, 0, nil) },
			second: func(ctx context.Context, g *robotiqGripper) error { return g.SetPercentOpen(ctx, 1, nil) },
		},
		{
			name: "Grab then SetPercentOpen",
			first: func(ctx context.Context, g *robotiqGripper) error {
				_, err := g.Grab(ctx, nil)
				return err
			},
			second: func(ctx context.Context, g *robotiqGripper) error { return g.SetPercentOpen(ctx, 1, nil) },
		},
		{
			name: "set DoCommand then Open",
			first: func(ctx context.Context, g *robotiqGripper) error {
				_, err := g.DoCommand(ctx, map[string]interface{}{"set": float64(fakeClosedStop)})
				return err
			},
			second: func(ctx context.Context, g *robotiqGripper) error { return g.Open(ctx, nil) },
		},
	} {
		t.Run(tc.name, func(t *testing.T) {
			ctx := context.Background()
			f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
			g := newTestGripper(conn, logging.NewTestLogger(t))

			type result struct {
				err error
				at  time.Time
			}
			firstCh := make(chan result, 1)
			go func() {
				err := tc.first(ctx, g)
				firstCh <- result{err, time.Now()}
			}()
			waitForMotionFromOpen(t, f)

			secondStart := time.Now()
			secondCh := make(chan error, 1)
			go func() { secondCh <- tc.second(ctx, g) }()

			select {
			case r := <-firstCh:
				test.That(t, r.err, test.ShouldBeError, context.Canceled)
				test.That(t, r.at.Sub(secondStart), test.ShouldBeLessThan, 300*time.Millisecond)
			case <-time.After(time.Second):
				t.Fatal("first move was not superseded")
			}
			select {
			case err := <-secondCh:
				test.That(t, err, test.ShouldBeNil)
			case <-time.After(5 * time.Second):
				t.Fatal("second move did not finish")
			}

			st := f.state()
			test.That(t, st.target, test.ShouldEqual, fakeOpenStop)
			test.That(t, st.pos, test.ShouldEqual, fakeOpenStop)
			test.That(t, st.sets, test.ShouldResemble, []string{
				"POS " + strconv.Itoa(fakeClosedStop), "GTO 1",
				"POS " + strconv.Itoa(fakeOpenStop), "GTO 1",
			})
		})
	}
}

func isMoving(t *testing.T, g *robotiqGripper) bool {
	t.Helper()
	moving, err := g.IsMoving(context.Background())
	test.That(t, err, test.ShouldBeNil)
	return moving
}

func TestContextCancelEndsMove(t *testing.T) {
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	ctx, cancel := context.WithCancel(context.Background())
	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)
	cancel()

	select {
	case err := <-errCh:
		test.That(t, err, test.ShouldBeError, context.Canceled)
	case <-time.After(300 * time.Millisecond):
		t.Fatal("move did not return after ctx cancel")
	}
	st := f.state()
	test.That(t, st.gto, test.ShouldBeTrue)
	test.That(t, st.sets, test.ShouldResemble, []string{"POS " + strconv.Itoa(fakeClosedStop), "GTO 1"})

	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	f.set(func(f *fakeRobotiq) { f.step = 50 })
	time.Sleep(100 * time.Millisecond)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestIsMoving(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	test.That(t, isMoving(t, g), test.ShouldBeFalse)

	firstCh := make(chan error, 1)
	go func() { firstCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)

	secondCh := make(chan error, 1)
	go func() { secondCh <- g.SetPercentOpen(ctx, 1, nil) }()
	deadline := time.Now().Add(time.Second)
	for {
		test.That(t, isMoving(t, g), test.ShouldBeTrue)
		if f.state().target == fakeOpenStop || time.Now().After(deadline) {
			break
		}
	}
	test.That(t, <-firstCh, test.ShouldBeError, context.Canceled)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	test.That(t, <-secondCh, test.ShouldBeNil)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)

	go func() { firstCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)
	test.That(t, isMoving(t, g), test.ShouldBeTrue)
	test.That(t, g.Stop(ctx, nil), test.ShouldBeNil)
	test.That(t, <-firstCh, test.ShouldBeError, context.Canceled)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestStreamingSetPercentOpen(t *testing.T) {
	ignore := goleak.IgnoreCurrent()
	t.Cleanup(func() { goleak.VerifyNone(t, ignore) })

	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 0)
	logger, logs := logging.NewObservedTestLogger(t)
	g := newTestGripper(conn, logger)

	const calls = 300
	errs := make([]chan error, calls)
	var last float64
	for i := range calls {
		last = float64(i%17) / 16
		errs[i] = make(chan error, 1)
		go func(p float64, ch chan error) { ch <- g.SetPercentOpen(ctx, p, nil) }(last, errs[i])
		deadline := time.Now().Add(time.Second)
		for {
			if len(f.state().sets) == 2*(i+1) {
				break
			}
			if time.Now().After(deadline) {
				t.Fatalf("call %d never sent its target", i)
			}
			time.Sleep(100 * time.Microsecond)
		}
		if i == calls-1 {
			f.set(func(f *fakeRobotiq) { f.step = 50 })
		}
	}
	for i := range calls - 1 {
		select {
		case err := <-errs[i]:
			test.That(t, err, test.ShouldBeError, context.Canceled)
		case <-time.After(time.Second):
			t.Fatalf("call %d never returned", i)
		}
	}
	select {
	case err := <-errs[calls-1]:
		test.That(t, err, test.ShouldBeNil)
	case <-time.After(5 * time.Second):
		t.Fatal("last call never returned")
	}

	want := int(math.Round(fakeClosedStop + last*(fakeOpenStop-fakeClosedStop)))
	st := f.state()
	test.That(t, st.target, test.ShouldEqual, want)
	test.That(t, st.pos, test.ShouldEqual, want)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
	test.That(t, logs.FilterLevelExact(zapcore.InfoLevel).Len()+logs.FilterLevelExact(zapcore.WarnLevel).Len()+
		logs.FilterLevelExact(zapcore.ErrorLevel).Len(), test.ShouldEqual, 0)
}

func TestProperties(t *testing.T) {
	_, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	props, err := g.Properties(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)
}

func TestPositionDoCommandsWarnOnce(t *testing.T) {
	ctx := context.Background()
	_, conn := newFakeRobotiq(t, 100, 50)
	logger, logs := logging.NewObservedTestLogger(t)
	g := newTestGripper(conn, logger)
	_, otherConn := newFakeRobotiq(t, 100, 50)
	other := newTestGripper(otherConn, logger)

	resp, err := g.DoCommand(ctx, map[string]interface{}{"get": true})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["pos"], test.ShouldEqual, 100)
	resp, err = g.DoCommand(ctx, map[string]interface{}{"set": 120.0})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, resp["position"], test.ShouldEqual, 120)
	_, err = g.DoCommand(ctx, map[string]interface{}{"set": 130.0, "wait": false})
	test.That(t, err, test.ShouldBeNil)

	warnings := logs.FilterMessageSnippet("will be removed in a future release").FilterLevelExact(zapcore.WarnLevel)
	test.That(t, warnings.Len(), test.ShouldEqual, 1)
	test.That(t, warnings.All()[0].Message, test.ShouldContainSubstring, `DoCommand "get" is deprecated`)

	_, err = other.DoCommand(ctx, map[string]interface{}{"set": 120.0})
	test.That(t, err, test.ShouldBeNil)
	warnings = logs.FilterMessageSnippet("will be removed in a future release")
	test.That(t, warnings.Len(), test.ShouldEqual, 2)
	test.That(t, warnings.All()[1].Message, test.ShouldContainSubstring, `DoCommand "set" is deprecated`)
}

func TestSetDoCommandMatchesSetPercentOpen(t *testing.T) {
	ctx := context.Background()
	run := func(move func(g *robotiqGripper) error) fakeState {
		t.Helper()
		f, conn := newFakeRobotiq(t, 100, 0)
		f.set(func(f *fakeRobotiq) { f.jump = true })
		g := newTestGripper(conn, logging.NewTestLogger(t))
		test.That(t, move(g), test.ShouldBeNil)
		return f.state()
	}
	for _, tc := range []struct {
		percent float64
		native  int
	}{
		{0, fakeClosedStop},
		{0.5, 115},
		{1, fakeOpenStop},
	} {
		viaAPI := run(func(g *robotiqGripper) error { return g.SetPercentOpen(ctx, tc.percent, nil) })
		viaDoCommand := run(func(g *robotiqGripper) error {
			resp, err := g.DoCommand(ctx, map[string]interface{}{"set": float64(tc.native)})
			test.That(t, resp["position"], test.ShouldEqual, tc.native)
			return err
		})
		test.That(t, viaAPI.target, test.ShouldEqual, tc.native)
		test.That(t, viaAPI.requests, test.ShouldResemble, []string{
			fmt.Sprintf("SET POS %d GTO 1", tc.native), "GET POS", "GET POS",
		})
		test.That(t, viaDoCommand.requests, test.ShouldResemble, viaAPI.requests)
	}
}

func TestGetDoCommandMatchesPercentOpen(t *testing.T) {
	ctx := context.Background()
	_, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	for _, p := range []float64{0, 0.5, 1} {
		test.That(t, g.SetPercentOpen(ctx, p, nil), test.ShouldBeNil)
		resp, err := g.DoCommand(ctx, map[string]interface{}{"get": true})
		test.That(t, err, test.ShouldBeNil)
		percent, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		fromGet := float64(resp["pos"].(int)-fakeClosedStop) / float64(fakeOpenStop-fakeClosedStop)
		test.That(t, percent, test.ShouldEqual, fromGet)
		test.That(t, percent, test.ShouldAlmostEqual, p, 1.0/(fakeClosedStop-fakeOpenStop))
	}
}

func requireTimeout(t *testing.T, err error) {
	t.Helper()
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, errors.Is(err, os.ErrDeadlineExceeded), test.ShouldBeTrue)
	test.That(t, errors.Is(err, context.Canceled), test.ShouldBeFalse)
	test.That(t, err.Error(), test.ShouldContainSubstring, "did not respond within")
}

func TestSilentGripperTimesOut(t *testing.T) {
	const timeout = 100 * time.Millisecond
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	g.exchangeTimeout = timeout

	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)
	f.set(func(f *fakeRobotiq) { f.silent = true })

	select {
	case err := <-errCh:
		requireTimeout(t, err)
	case <-time.After(4 * timeout):
		t.Fatal("move did not time out")
	}

	start := time.Now()
	moving, err := g.IsMoving(ctx)
	requireTimeout(t, err)
	test.That(t, moving, test.ShouldBeFalse)
	test.That(t, g.opMgr.OpRunning(), test.ShouldBeFalse)

	requireTimeout(t, g.Stop(ctx, nil))
	test.That(t, time.Since(start), test.ShouldBeLessThan, 4*timeout)
}

func TestStopDuringSilentMoveReturns(t *testing.T) {
	const timeout = 100 * time.Millisecond
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, fakeOpenStop, 1)
	g := newTestGripper(conn, logging.NewTestLogger(t))
	g.exchangeTimeout = timeout

	errCh := make(chan error, 1)
	go func() { errCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitForMotionFromOpen(t, f)
	f.set(func(f *fakeRobotiq) { f.silent = true })

	start := time.Now()
	requireTimeout(t, g.Stop(ctx, nil))
	test.That(t, time.Since(start), test.ShouldBeLessThan, 4*timeout)
	err := <-errCh
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, g.opMgr.OpRunning(), test.ShouldBeFalse)
}

func waitFor(t *testing.T, what string, cond func() bool) {
	t.Helper()
	deadline := time.Now().Add(2 * time.Second)
	for !cond() {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(100 * time.Microsecond)
	}
}

func TestOlderWaitingMoveDoesNotOverwriteNewer(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 0)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	held, release := make(chan struct{}), make(chan struct{})
	f.set(func(f *fakeRobotiq) { f.held, f.release = held, release })
	aCh := make(chan error, 1)
	go func() { aCh <- g.SetPercentOpen(ctx, 0, nil) }()
	<-held

	bCh := make(chan error, 1)
	go func() { bCh <- g.SetPercentOpen(ctx, 1, nil) }()
	waitFor(t, "B to wait for the slot", func() bool { return g.moveSeq.Load() == 2 })
	time.Sleep(10 * time.Millisecond)

	cCh := make(chan error, 1)
	go func() { cCh <- g.SetPercentOpen(ctx, 0.5, nil) }()
	waitFor(t, "C to wait for the slot", func() bool { return g.moveSeq.Load() == 3 })
	time.Sleep(10 * time.Millisecond)

	f.set(func(f *fakeRobotiq) { f.step = 50 })
	close(release)

	test.That(t, <-aCh, test.ShouldBeError, context.Canceled)
	test.That(t, <-bCh, test.ShouldBeError, context.Canceled)
	cErr := <-cCh
	if cErr != nil {
		test.That(t, cErr, test.ShouldBeError, context.Canceled)
	}

	waitFor(t, "the jaw to settle", func() bool { return !isMoving(t, g) })
	st := f.state()
	test.That(t, st.sets, test.ShouldResemble, []string{"POS 227", "GTO 1", "POS 115", "GTO 1"})
	test.That(t, st.target, test.ShouldEqual, 115)
	test.That(t, st.pos, test.ShouldEqual, 115)
}

func TestConcurrentBurstLastEnteredWins(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 0)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	const calls = 50
	var wg sync.WaitGroup
	var lastTarget int
	for i := range calls {
		lastTarget = 10 + i*4
		wg.Add(1)
		go func(pos int) {
			defer wg.Done()
			_, err := g.DoCommand(ctx, map[string]interface{}{"set": float64(pos)})
			if err != nil {
				test.That(t, err, test.ShouldBeError, context.Canceled)
			}
		}(lastTarget)
		waitFor(t, "call to enter", func() bool { return g.moveSeq.Load() == uint64(i+1) })
	}
	f.set(func(f *fakeRobotiq) { f.step = 50 })
	wg.Wait()

	waitFor(t, "the jaw to settle", func() bool { return !isMoving(t, g) })
	st := f.state()
	test.That(t, st.target, test.ShouldEqual, lastTarget)
	test.That(t, st.sets[len(st.sets)-2], test.ShouldEqual, "POS "+strconv.Itoa(lastTarget))
	test.That(t, g.movesBusy.Load(), test.ShouldEqual, 0)
}

func TestIsMovingHasNoGapAcrossSupersede(t *testing.T) {
	ctx := context.Background()
	f, conn := newFakeRobotiq(t, 100, 0)
	f.set(func(f *fakeRobotiq) { f.jump = true })
	g := newTestGripper(conn, logging.NewTestLogger(t))

	aCh := make(chan error, 1)
	go func() { aCh <- g.SetPercentOpen(ctx, 0, nil) }()
	waitFor(t, "A to reach its target", func() bool { return f.state().pos == fakeClosedStop })

	stop := make(chan struct{})
	sawFalse := make(chan bool, 1)
	go func() {
		seen := false
		for {
			select {
			case <-stop:
				sawFalse <- seen
				return
			default:
			}
			if moving, err := g.IsMoving(ctx); err == nil && !moving {
				seen = true
			}
		}
	}()

	bCh := make(chan error, 1)
	go func() { bCh <- g.SetPercentOpen(ctx, 1, nil) }()
	waitFor(t, "B to send its target", func() bool { return len(f.state().sets) == 4 })
	close(stop)

	test.That(t, <-sawFalse, test.ShouldBeFalse)
	test.That(t, <-aCh, test.ShouldBeError, context.Canceled)
	test.That(t, <-bCh, test.ShouldBeNil)
	test.That(t, isMoving(t, g), test.ShouldBeFalse)
}

func TestDeprecatedDoCommandResponses(t *testing.T) {
	ctx := context.Background()
	_, conn := newFakeRobotiq(t, 100, 50)
	g := newTestGripper(conn, logging.NewTestLogger(t))

	notice := func(key string) string {
		return fmt.Sprintf("DoCommand %q is deprecated and will be removed in a future release; "+
			"use the gripper API's SetPercentOpen and GetPercentOpen instead", key)
	}
	for range 2 {
		resp, err := g.DoCommand(ctx, map[string]interface{}{"get": true})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"pos": 100, "deprecated": notice("get")})

		resp, err = g.DoCommand(ctx, map[string]interface{}{"set": 100.0})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"position": 100, "deprecated": notice("set")})

		resp, err = g.DoCommand(ctx, map[string]interface{}{"set": 100.0, "wait": false})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp, test.ShouldResemble, map[string]interface{}{"position": 100, "deprecated": notice("set")})
	}

	resp, err := g.DoCommand(ctx, map[string]interface{}{"other": true})
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, resp, test.ShouldBeNil)
}
