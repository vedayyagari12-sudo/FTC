package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

/** Close Blue Alliance 1. Start pose (83, 136), heading 270 deg. */
public class CloseBlueAlliance1Paths {
    public static class Paths {
        public PathChain Path1;
        public PathChain Path2;
        public PathChain Path3;

        public Paths(Follower follower) {
            Path1 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(83, 136), new Pose(83, 110)))
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                .build();

            Path2 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(83, 110), new Pose(133, 68.2)))
                .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(0))
                .build();

            Path3 = follower.pathBuilder().addPath(
                    new BezierLine(new Pose(133, 68.2), new Pose(134, 10)))
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(180))
                .build();
        }
    }
}
