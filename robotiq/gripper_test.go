package robotiq

import (
	"bufio"
	"context"
	"net"
	"strings"
	"testing"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
)

// fakeHardware answers the gripper's text protocol on conn the way a 2F gripper does: it moves
// the jaws to the requested position only while the go-to bit is set.
type fakeHardware struct {
	gto      string
	pos, req string
	sets     []string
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
		case fields[0] == "SET":
			f.sets = append(f.sets, fields[1]+" "+fields[2])
		case fields[1] == "POS":
			if f.gto == "1" {
				f.pos = f.req
			}
			reply = "POS " + f.pos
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
	hw := &fakeHardware{gto: "1", pos: "3", req: "3"}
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
