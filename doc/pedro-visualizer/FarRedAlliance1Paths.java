package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

/** Far Red Alliance 1. Start pose (64, 135), heading 270 deg. */
public class FarRedAlliance1Paths {
    public static class Paths {
        public PathChain Path1;
        public PathChain Path2;
        public PathChain Path3;
        public PathChain Path4;

        public Paths(Follower follower) {
            Path1 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(64, 135), new Pose(57, 113)))
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                .build();

            Path2 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(57, 113), new Pose(49.7, 133.8)))
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(90))
                .build();

            Path3 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(49.7, 133.8), new Pose(57, 113)))
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(270))
                .build();

            Path4 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(57, 113), new Pose(10, 125.1)))
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                .build();
        }
    }
}
