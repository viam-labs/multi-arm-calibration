package touch

import (
	"context"
	"fmt"
	"math"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"

	"github.com/viam-labs/multi-arm-calibration/internal/solver"
)

type driver interface {
	DriveTo(ctx context.Context, switchName string) error
}

type poser interface {
	Capture(ctx context.Context, armName string) (spatialmath.Pose, error)
}

type Result struct {
	Transform     spatialmath.Pose
	ResidualsMM   []float64
	RMSResidualMM float64
}

// Calibrate drives both arms through their saved touch points, captures each
// arm's touch tip in its own base frame, and returns the pose of arms[1]'s base
// in arms[0]'s base frame, plus per-touch fit residuals.
//
// The transform is NOT a frame block for parent = arms[0]: that parent is
// arms[0]'s flange. To place arms[1] under world, compose it onto arms[0]'s
// world pose: world_T_arms1 = world_T_arms0 · Transform.
func Calibrate(ctx context.Context, cfg *Config, d driver, p poser) (Result, error) {
	if len(cfg.Arms) != 2 {
		return Result{}, fmt.Errorf("calibrate needs exactly two arms, got %d", len(cfg.Arms))
	}

	points := make(map[string][]r3.Vector, len(cfg.Arms))
	for _, a := range cfg.Arms {
		pts, err := captureArm(ctx, a, d, p)
		if err != nil {
			return Result{}, err
		}
		points[a.Name] = pts
	}

	from, to := points[cfg.Arms[1].Name], points[cfg.Arms[0].Name]
	t, err := solver.Solve(from, to)
	if err != nil {
		return Result{}, err
	}
	residuals := solver.Residuals(t, from, to)
	return Result{Transform: t, ResidualsMM: residuals, RMSResidualMM: rms(residuals)}, nil
}

func rms(xs []float64) float64 {
	var sum float64
	for _, x := range xs {
		sum += x * x
	}
	return math.Sqrt(sum / float64(len(xs)))
}

func captureArm(ctx context.Context, a ArmConfig, d driver, p poser) ([]r3.Vector, error) {
	if err := d.DriveTo(ctx, a.HomePosition); err != nil {
		return nil, fmt.Errorf("arm %q: drive to home: %w", a.Name, err)
	}

	pts := make([]r3.Vector, 0, len(a.PositionSavers))
	for i, saver := range a.PositionSavers {
		if err := d.DriveTo(ctx, saver); err != nil {
			return nil, fmt.Errorf("arm %q: drive to saver[%d]=%q: %w", a.Name, i, saver, err)
		}
		pose, err := p.Capture(ctx, a.Name)
		if err != nil {
			return nil, fmt.Errorf("arm %q: capture at saver[%d]=%q: %w", a.Name, i, saver, err)
		}
		pts = append(pts, spatialmath.TransformPointByPose(pose, a.TCPOffsetMM))
	}

	if err := d.DriveTo(ctx, a.HomePosition); err != nil {
		return nil, fmt.Errorf("arm %q: return to home: %w", a.Name, err)
	}
	return pts, nil
}
