package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * AimLog - records what the turret does while it aims, one line per loop, and writes /sdcard/FIRST/aim_<time>.csv at STOP.
 * For tuning AIM_* in HiveTags. All angles are degrees, + = RIGHT.
 */
public class AimLog {
    private static final int MAX_LINES = 30000; // several minutes; stops recording after that
    private final StringBuilder lines = new StringBuilder("seconds,mode,turret,target,speed,power,new_frame,frame_age_ms,tags,shooter_off,range_in\n");
    private int count = 0;

    public void add(double seconds, String mode, double turretDeg, double targetDeg, double degPerSec, double power,
                    boolean newFrame, double frameAgeMs, int tags, double shooterOffDeg, double rangeIn) {
        if (count++ >= MAX_LINES) return;
        lines.append(String.format(Locale.US, "%.3f,%s,%.2f,%.2f,%.0f,%.3f,%d,%.0f,%d,%.2f,%.1f\n",
                seconds, mode, turretDeg, targetDeg, degPerSec, power, newFrame ? 1 : 0, frameAgeMs, tags, shooterOffDeg, rangeIn));
    }

    public void write() {
        if (count == 0) return;
        String name = "aim_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        ReadWriteFile.writeFile(new File(AppUtil.FIRST_FOLDER, name), lines.toString());
    }
}
