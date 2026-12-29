package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

public class ColorDetector {

    // Reference colors as {R, G, B}. Tune these using telemetry.
    private static final int[] RED    = {255,  60,  40};
    private static final int[] GREEN  = { 60, 255, 150};
    private static final int[] BLUE   = { 50, 120, 255};
    private static final int[] YELLOW = {200, 255,  70};

    // How far a reading can be from a reference and still count
    private static final double MAX_DISTANCE = 90;

    // Below this raw strength, assume nothing is in front of the sensor
    private static final float MIN_SIGNAL = 0.01f;

    //
    // Returns {R, G, B} from 0-255, scaled so the strongest channel is 255.
    // This keeps readings fairly steady as distance and brightness change.
    // Returns {0, 0, 0} if the signal is too weak.
    //
    public static int[] readRGB(NormalizedColorSensor sensor) {
        NormalizedRGBA c = sensor.getNormalizedColors();
        float max = Math.max(c.red, Math.max(c.green, c.blue));

        if (max < MIN_SIGNAL) {
            return new int[] {0, 0, 0};
        }

        return new int[] {
                Math.round(c.red / max * 255),
                Math.round(c.green / max * 255),
                Math.round(c.blue / max * 255)
        };
    }

    //
    // Returns two booleans for the closest color:
    //   BLUE   = {true,  true}
    //   RED    = {true,  false}
    //   GREEN  = {false, true}
    //   YELLOW = {false, false}
    // Returns null if no color is close enough.
    //
    public static boolean[] detectColor(int[] rgb) {
        int[][] references = {BLUE, RED, GREEN, YELLOW};
        boolean[][] results = {
                //Blue and Close
                {true, true},
                //Blue and Far
                {true, false},
                //Red and Close
                {false, true},
                //Red and Far
                {false, false}
        };


        // This is basically an error checker, what this does is
        //  it looks for the closest answer to teh reading we get.
        boolean[] best = null;
        double bestDistance = MAX_DISTANCE;

        for (int i = 0; i < references.length; i++) {
            double dr = rgb[0] - references[i][0];
            double dg = rgb[1] - references[i][1];
            double db = rgb[2] - references[i][2];
            double distance = Math.sqrt(dr * dr + dg * dg + db * db);

            if (distance < bestDistance) {
                bestDistance = distance;
                best = results[i];
            }
        }
        return best;
    }
}