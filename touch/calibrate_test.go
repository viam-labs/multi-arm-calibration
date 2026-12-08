package touch

import (
	"context"
	"errors"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"

	"github.com/viam-labs/multi-arm-calibration/internal/posdriver"
	"github.com/viam-labs/multi-arm-calibration/internal/posesource"
)

func poseAtPoint(x, y, z float64) spatialmath.Pose {
	return spatialmath.NewPoseFromPoint(r3.Vector{X: x, Y: y, Z: z})
}

func TestCalibrateRecoversKnownTransform(t *testing.T) {
	ctx := context.Background()
	cfg := validConfig()

	wantT := spatialmath.NewPose(
		r3.Vector{X: 500, Y: 200, Z: 0},
		&spatialmath.OrientationVectorDegrees{OZ: 1, Theta: 45},
	)

	armATCPs := []spatialmath.Pose{
		poseAtPoint(100, 0, 0),
		poseAtPoint(0, 100, 0),
		poseAtPoint(0, 0, 100),
		poseAtPoint(50, 50, 50),
	}
	// wantT is arm-2's pose relative to arm-1. Same physical point P has
	// coords P_a1 in arm-1's frame and P_a2 = wantT⁻¹ · P_a1 in arm-2's.
	inv := spatialmath.PoseInverse(wantT)
	armBTCPs := make([]spatialmath.Pose, len(armATCPs))
	for i, pose := range armATCPs {
		armBTCPs[i] = spatialmath.NewPoseFromPoint(spatialmath.TransformPointByPose(inv, pose.Point()))
	}

	p := posesource.NewFake(map[string][]spatialmath.Pose{
		"arm_a": armATCPs,
		"arm_b": armBTCPs,
	})
	d := posdriver.NewFake(
		"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4",
		"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4",
	)

	got, err := Calibrate(ctx, cfg, d, p)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, spatialmath.PoseAlmostCoincidentEps(got.Transform, wantT, 1e-6), test.ShouldBeTrue)
	test.That(t, len(got.ResidualsMM), test.ShouldEqual, 4)
	test.That(t, got.RMSResidualMM, test.ShouldBeLessThan, 1e-6)
}

// flangeForTip returns the flange pose that puts a tip at offset (flange frame) onto tip.
func flangeForTip(tip, offset r3.Vector, o spatialmath.Orientation) spatialmath.Pose {
	rotated := spatialmath.TransformPointByPose(spatialmath.NewPoseFromOrientation(o), offset)
	return spatialmath.NewPose(tip.Sub(rotated), o)
}

func TestCalibrateAppliesTCPOffset(t *testing.T) {
	ctx := context.Background()

	wantT := spatialmath.NewPose(
		r3.Vector{X: -1500, Y: 80, Z: 5},
		&spatialmath.OrientationVectorDegrees{OZ: 1, Theta: 10},
	)
	inv := spatialmath.PoseInverse(wantT)

	tipsA := []r3.Vector{{X: 700, Y: 0, Z: 0}, {X: 900, Y: 200, Z: 0}, {X: 700, Y: 300, Z: 100}, {X: 850, Y: -150, Z: 50}}
	orientsA := []spatialmath.Orientation{
		&spatialmath.OrientationVectorDegrees{OZ: -1},
		&spatialmath.OrientationVectorDegrees{OX: 0.3, OZ: -1, Theta: 30},
		&spatialmath.OrientationVectorDegrees{OY: -0.4, OZ: -1, Theta: -45},
		&spatialmath.OrientationVectorDegrees{OX: -0.2, OY: 0.2, OZ: -1, Theta: 90},
	}
	orientsB := []spatialmath.Orientation{
		&spatialmath.OrientationVectorDegrees{OX: 0.5, OZ: -1, Theta: 15},
		&spatialmath.OrientationVectorDegrees{OZ: -1, Theta: 120},
		&spatialmath.OrientationVectorDegrees{OY: 0.3, OZ: -1},
		&spatialmath.OrientationVectorDegrees{OX: 0.1, OY: -0.5, OZ: -1, Theta: -60},
	}
	offsetA := r3.Vector{Z: 150}
	offsetB := r3.Vector{X: 10, Z: 95}

	flangesA := make([]spatialmath.Pose, len(tipsA))
	flangesB := make([]spatialmath.Pose, len(tipsA))
	for i, tip := range tipsA {
		flangesA[i] = flangeForTip(tip, offsetA, orientsA[i])
		flangesB[i] = flangeForTip(spatialmath.TransformPointByPose(inv, tip), offsetB, orientsB[i])
	}
	newPoser := func() *posesource.Fake {
		return posesource.NewFake(map[string][]spatialmath.Pose{"arm_a": flangesA, "arm_b": flangesB})
	}
	newDriver := func() *posdriver.Fake {
		return posdriver.NewFake(
			"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4",
			"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4",
		)
	}

	cfg := validConfig()
	cfg.Arms[0].TCPOffsetMM = offsetA
	cfg.Arms[1].TCPOffsetMM = offsetB
	got, err := Calibrate(ctx, cfg, newDriver(), newPoser())
	test.That(t, err, test.ShouldBeNil)
	test.That(t, spatialmath.PoseAlmostCoincidentEps(got.Transform, wantT, 1e-6), test.ShouldBeTrue)
	test.That(t, got.RMSResidualMM, test.ShouldBeLessThan, 1e-6)

	noOffset, err := Calibrate(ctx, validConfig(), newDriver(), newPoser())
	test.That(t, err, test.ShouldBeNil)
	test.That(t, noOffset.RMSResidualMM, test.ShouldBeGreaterThan, 1)
}

func TestCalibrateResidualsFlagBadTouch(t *testing.T) {
	ctx := context.Background()
	cfg := validConfig()

	pts := []spatialmath.Pose{
		poseAtPoint(100, 0, 0), poseAtPoint(0, 100, 0),
		poseAtPoint(0, 0, 100), poseAtPoint(50, 50, 50),
	}
	missed := append([]spatialmath.Pose{}, pts...)
	missed[2] = poseAtPoint(0, 0, 110)

	p := posesource.NewFake(map[string][]spatialmath.Pose{"arm_a": pts, "arm_b": missed})
	d := posdriver.NewFake(
		"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4",
		"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4",
	)

	got, err := Calibrate(ctx, cfg, d, p)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, got.RMSResidualMM, test.ShouldBeGreaterThan, 1)
}

func TestCalibrateDrivesArmsInOrder(t *testing.T) {
	ctx := context.Background()
	cfg := validConfig()

	captures := []spatialmath.Pose{
		poseAtPoint(100, 0, 0), poseAtPoint(0, 100, 0),
		poseAtPoint(0, 0, 100), poseAtPoint(50, 50, 50),
	}
	p := posesource.NewFake(map[string][]spatialmath.Pose{
		"arm_a": captures,
		"arm_b": captures,
	})
	d := posdriver.NewFake(
		"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4",
		"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4",
	)

	_, err := Calibrate(ctx, cfg, d, p)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, d.Calls, test.ShouldResemble, []string{
		"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4", "arm_a_home",
		"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4", "arm_b_home",
	})
}

func TestCalibratePropagatesDriveError(t *testing.T) {
	ctx := context.Background()
	cfg := validConfig()

	p := posesource.NewFake(map[string][]spatialmath.Pose{
		"arm_a": {poseAtPoint(100, 0, 0)},
	})
	d := posdriver.NewFake("arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4")
	boom := errors.New("boom")
	d.Errors["arm_a_p2"] = boom

	_, err := Calibrate(ctx, cfg, d, p)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, errors.Is(err, boom), test.ShouldBeTrue)
}

func TestCalibratePropagatesCaptureError(t *testing.T) {
	ctx := context.Background()
	cfg := validConfig()

	p := posesource.NewFake(map[string][]spatialmath.Pose{
		"arm_a": {poseAtPoint(100, 0, 0)},
	})
	d := posdriver.NewFake(
		"arm_a_home", "arm_a_p1", "arm_a_p2", "arm_a_p3", "arm_a_p4",
		"arm_b_home", "arm_b_p1", "arm_b_p2", "arm_b_p3", "arm_b_p4",
	)

	_, err := Calibrate(ctx, cfg, d, p)
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "capture at saver[1]")
}
