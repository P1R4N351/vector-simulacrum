package main

import (
	"context"
	"crypto/tls"
	"crypto/x509"
	"encoding/json"
	"errors"
	"fmt"
	p "github.com/fforchino/vector-go-sdk/pkg/vectorpb"
	"google.golang.org/grpc"
	"google.golang.org/grpc/credentials"
	"google.golang.org/grpc/metadata"
	"math"
	"os"
	"sync"
	"time"
)

type row = map[string]interface{}

func run() error {
	var cfg struct{ Name, IP, Cert, Token string }
	if err := json.NewDecoder(os.Stdin).Decode(&cfg); err != nil {
		return err
	}
	roots := x509.NewCertPool()
	if !roots.AppendCertsFromPEM([]byte(cfg.Cert)) {
		return errors.New("certificate missing")
	}
	ctx, cancel := context.WithTimeout(context.Background(), 80*time.Second)
	defer cancel()
	ctx = metadata.AppendToOutgoingContext(ctx, "authorization", "Bearer "+cfg.Token)
	conn, e := grpc.DialContext(ctx, cfg.IP+":443", grpc.WithTransportCredentials(credentials.NewTLS(&tls.Config{RootCAs: roots, ServerName: "Vector-" + cfg.Name})))
	if e != nil {
		return e
	}
	defer conn.Close()
	client := p.NewExternalInterfaceClient(conn)
	start := time.Now()
	var mu sync.Mutex
	var last time.Time
	log := func(r row) {
		mu.Lock()
		defer mu.Unlock()
		r["t"] = time.Since(start).Seconds()
		json.NewEncoder(os.Stdout).Encode(r)
	}
	battery := func() error {
		c, end := context.WithTimeout(ctx, 6*time.Second)
		defer end()
		b, e := client.BatteryState(c, &p.BatteryStateRequest{})
		if e != nil {
			return e
		}
		log(row{"k": "battery", "dock": b.IsOnChargerPlatform, "charging": b.IsCharging, "volts": b.BatteryVolts})
		if !b.IsOnChargerPlatform || b.BatteryVolts < 3.6 {
			return errors.New("dock/voltage guard")
		}
		return nil
	}
	if e = battery(); e != nil {
		return e
	}
	stream, e := client.EventStream(ctx, &p.EventRequest{ConnectionId: fmt.Sprintf("joint-%d", time.Now().UnixNano()), ListType: &p.EventRequest_WhiteList{WhiteList: &p.FilterList{List: []string{"robot_state"}}}})
	if e != nil {
		return e
	}
	go func() {
		for {
			r, e := stream.Recv()
			if e != nil {
				cancel()
				return
			}
			s := r.GetEvent().GetRobotState()
			if s == nil {
				continue
			}
			if s.Status&uint32(p.RobotStatus_ROBOT_STATUS_IS_ON_CHARGER) == 0 {
				cancel()
				return
			}
			log(row{"k": "s", "head": s.HeadAngleRad, "lift": s.LiftHeightMm, "gyro": []float32{s.Gyro.X, s.Gyro.Y, s.Gyro.Z}, "wl": s.LeftWheelSpeedMmps, "wr": s.RightWheelSpeedMmps, "status": s.Status})
			mu.Lock()
			last = time.Now()
			mu.Unlock()
		}
	}()
	ctrl, e := client.BehaviorControl(ctx)
	if e != nil {
		return e
	}
	e = ctrl.Send(&p.BehaviorControlRequest{RequestType: &p.BehaviorControlRequest_ControlRequest{ControlRequest: &p.ControlRequest{Priority: p.ControlRequest_OVERRIDE_BEHAVIORS}}})
	if e != nil {
		return e
	}
	for {
		r, e := ctrl.Recv()
		if e != nil {
			return e
		}
		if r.GetControlGrantedResponse() != nil {
			break
		}
	}
	go func() {
		for {
			r, e := ctrl.Recv()
			if e != nil || r.GetControlLostEvent() != nil {
				cancel()
				return
			}
		}
	}()
	time.Sleep(1400 * time.Millisecond)
	tag := int32(2400000 + time.Now().UnixNano()%100000)
	for _, joint := range []string{"head", "lift"} {
		seq := []int{-22, 45, -22, 45, -22, 45, -22, 0}
		if joint == "lift" {
			seq = []int{0, 1, 0, 1, 0, 1, 0}
		}
		for _, target := range seq {
			mu.Lock()
			age := time.Since(last)
			mu.Unlock()
			if age > 500*time.Millisecond {
				return errors.New("stale state stream")
			}
			tag++
			c, end := context.WithTimeout(ctx, 6*time.Second)
			var code uint32
			if joint == "head" {
				log(row{"k": "c", "name": joint, "deg": target})
				r, err := client.SetHeadAngle(c, &p.SetHeadAngleRequest{AngleRad: float32(float64(target) * math.Pi / 180), MaxSpeedRadPerSec: 10, AccelRadPerSec2: 10, IdTag: tag})
				e = err
				code = uint32(r.GetResult().GetCode())
			} else {
				log(row{"k": "c", "name": joint, "norm": target})
				r, err := client.SetLiftHeight(c, &p.SetLiftHeightRequest{HeightMm: float32(32 + 60*target), MaxSpeedRadPerSec: 10, AccelRadPerSec2: 10, IdTag: tag})
				e = err
				code = uint32(r.GetResult().GetCode())
			}
			end()
			if e != nil {
				return e
			}
			log(row{"k": "c", "name": joint + "_done", "code": code})
			if code != 0 {
				return fmt.Errorf("action code %d", code)
			}
			time.Sleep(1450 * time.Millisecond)
		}
	}
	return battery()
}
func main() {
	if e := run(); e != nil {
		fmt.Fprintln(os.Stderr, e)
		os.Exit(1)
	}
}
