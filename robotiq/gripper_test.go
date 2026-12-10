package robotiq

import (
	"bufio"
	"context"
	"net"
	"slices"
	"strings"
	"testing"

	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/resource"
)

// fakeHardware answers the gripper's text protocol on conn the way a 2F gripper does: it moves
// the jaws to the requested position only while the go-to bit is set, and activation, which
// completes at once, closes and opens the jaws.
type fakeHardware struct {
	gto           string
	pos, req      string
	act, sta, flt string
	obj           string
	sets          []string
	jawMoves      int
}

func (f *fakeHardware) moveTo(pos string) {
	if pos != f.pos {
		f.pos = pos
		f.jawMoves++
	}
}

func (f *fakeHardware) serve(conn net.Conn) {
	r := bufio.NewReader(conn)
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		fields := strings.Fields(line)
		reply := "ack"
		switch {
		case fields[0] == "SET" && fields[1] == "GTO":
			f.gto = fields[2]
		case fields[0] == "SET" && fields[1] == "POS":
			f.req = fields[2]
		case fields[0] == "SET" && fields[1] == "ACT":
			f.sets = append(f.sets, "ACT "+fields[2])
			f.act = fields[2]
			if f.act == "0" {
				f.sta, f.gto = "0", "0"
			} else {
				f.moveTo("230")
				f.moveTo("3")
				f.sta, f.flt = "3", "0"
			}
		case fields[0] == "SET":
			f.sets = append(f.sets, fields[1]+" "+fields[2])
		case fields[1] == "POS":
			if f.gto == "1" && f.act == "1" {
				f.moveTo(f.req)
			}
			reply = "POS " + f.pos
		case fields[1] == "ACT":
			reply = "ACT " + f.act
		case fields[1] == "STA":
			reply = "STA " + f.sta
		case fields[1] == "FLT":
			reply = "FLT " + f.flt
		case fields[1] == "OBJ":
			reply = "OBJ " + f.obj
		default:
			reply = fields[1] + " 0"
		}
		if _, err := conn.Write([]byte(reply + "\n")); err != nil {
			return
		}
	}
}

func testGripper(t *testing.T) (*robotiqGripper, *fakeHardware) {
	t.Helper()
	client, server := net.Pipe()
	hw := &fakeHardware{gto: "1", pos: "3", req: "3", act: "1", sta: "3", flt: "0", obj: "3"}
	go hw.serve(server)
	t.Cleanup(func() { client.Close(); server.Close() })
	return &robotiqGripper{
		conn:       client,
		openLimit:  "3",
		closeLimit: "230",
		logger:     logging.NewTestLogger(t),
		opMgr:      operation.NewSingleOperationManager(),
	}, hw
}

func TestMovesAfterStop(t *testing.T) {
	ctx := context.Background()
	for name, move := range map[string]func(g *robotiqGripper) error{
		"Grab": func(g *robotiqGripper) error { _, err := g.Grab(ctx, nil); return err },
		"set": func(g *robotiqGripper) error {
			_, err := g.DoCommand(ctx, map[string]interface{}{"set": 230.0})
			return err
		},
		"set without waiting": func(g *robotiqGripper) error {
			_, err := g.DoCommand(ctx, map[string]interface{}{"set": 230.0, "wait": false})
			return err
		},
	} {
		t.Run(name, func(t *testing.T) {
			g, _ := testGripper(t)
			if err := g.Stop(ctx, nil); err != nil {
				t.Fatal(err)
			}

			if err := move(g); err != nil {
				t.Fatal(err)
			}

			got, err := g.DoCommand(ctx, map[string]interface{}{"get": true})
			if err != nil {
				t.Fatal(err)
			}
			if got["pos"] != 230 {
				t.Fatalf("jaws at %v after a move to 230 that followed a Stop", got["pos"])
			}
		})
	}
}

func TestValidateForceAndSpeed(t *testing.T) {
	five, big := 5, 256
	if _, _, err := (&Config{Host: "h", Force: &five, Speed: &five}).Validate("g"); err != nil {
		t.Errorf("force and speed 5: %v", err)
	}
	if _, _, err := (&Config{Host: "h", Force: &big}).Validate("g"); err == nil {
		t.Error("force 256: no error")
	}
	if _, _, err := (&Config{Host: "h", Speed: &big}).Validate("g"); err == nil {
		t.Error("speed 256: no error")
	}
}

func startFake(t *testing.T, hw *fakeHardware) (*robotiqGripper, error) {
	t.Helper()
	client, server := net.Pipe()
	go hw.serve(server)
	t.Cleanup(func() { client.Close(); server.Close() })
	conf := resource.Config{Name: "gripper", API: gripper.API, Model: Model}
	return startGripper(context.Background(), client, conf, &Config{Host: "h"}, logging.NewTestLogger(t))
}

func TestStartKeepsAnActivatedGripperWhereItIs(t *testing.T) {
	t.Parallel()
	// GTO 0 is what a Stop before the module's restart leaves; OBJ 2 is a part held in the jaws.
	hw := &fakeHardware{gto: "0", pos: "180", req: "230", act: "1", sta: "3", flt: "0", obj: "2"}
	g, err := startFake(t, hw)
	if err != nil {
		t.Fatal(err)
	}

	if hw.jawMoves != 0 || hw.pos != "180" {
		t.Fatalf("jaws moved %d times to %s at the start of an activated gripper", hw.jawMoves, hw.pos)
	}
	if slices.Contains(hw.sets, "ACT 0") {
		t.Fatalf("the module reset an activated gripper: %v", hw.sets)
	}

	if _, err := g.DoCommand(context.Background(), map[string]interface{}{"set": 3.0}); err != nil {
		t.Fatal(err)
	}
	if hw.pos != "3" {
		t.Fatalf("jaws at %s after a set to 3", hw.pos)
	}
}

func TestStartActivatesAGripperThatIsNotReady(t *testing.T) {
	t.Parallel()
	for name, hw := range map[string]*fakeHardware{
		"not activated":   {gto: "0", pos: "0", req: "0", act: "0", sta: "0", flt: "0", obj: "0"},
		"activating":      {gto: "0", pos: "0", req: "0", act: "1", sta: "1", flt: "0", obj: "0"},
		"after a fault":   {gto: "1", pos: "100", req: "100", act: "1", sta: "3", flt: "14", obj: "0"},
		"in auto release": {gto: "0", pos: "3", req: "3", act: "1", sta: "0", flt: "15", obj: "0"},
	} {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			g, err := startFake(t, hw)
			if err != nil {
				t.Fatal(err)
			}

			if hw.act != "1" || hw.sta != "3" || hw.flt != "0" {
				t.Fatalf("gripper not activated after the start: ACT %s STA %s FLT %s", hw.act, hw.sta, hw.flt)
			}
			if _, err := g.DoCommand(context.Background(), map[string]interface{}{"set": 230.0}); err != nil {
				t.Fatal(err)
			}
			if hw.pos != "230" {
				t.Fatalf("jaws at %s after a set to 230", hw.pos)
			}
		})
	}
}
