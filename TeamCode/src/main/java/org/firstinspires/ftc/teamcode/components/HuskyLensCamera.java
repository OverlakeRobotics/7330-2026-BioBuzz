package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class HuskyLensCamera {
    public static final int SCREEN_WIDTH = 320;
    public static final int SCREEN_HEIGHT = 240;
    public static final int CENTER_X = SCREEN_WIDTH / 2;
    public static final int CENTER_Y = SCREEN_HEIGHT / 2;

    public static class TagSighting {
        public final int id;
        public final int x;
        public final int y;
        public final int width;
        public final int height;

        private TagSighting(HuskyLens.Block block) {
            id = block.id;
            x = block.x;
            y = block.y;
            width = block.width;
            height = block.height;
        }

        public int xErrorPx() {
            return x - CENTER_X;
        }

        @Override
        public String toString() {
            return String.format("ID %d, center (%d, %d), size %d x %d",
                    id, x, y, width, height);
        }
    }

    private final HuskyLens huskyLens;
    private HuskyLens.Block[] lastBlocks = new HuskyLens.Block[0];
    private final List<TagSighting> tags = new ArrayList<>();

    public HuskyLensCamera(HardwareMap hardwareMap) {
        this(hardwareMap, "huskylens");
    }

    public HuskyLensCamera(HardwareMap hardwareMap, String deviceName) {
        huskyLens = hardwareMap.get(HuskyLens.class, deviceName);
    }


    public boolean isConnected() {
        return huskyLens.knock();
    }

    /** Selects the HuskyLens built-in AprilTag detector. No tag training is needed. */
    public void start() {
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    }

    /** Reads the camera once. Call once each OpMode loop. */
    public boolean update() {
        HuskyLens.Block[] blocks = huskyLens.blocks();
        lastBlocks = blocks == null ? new HuskyLens.Block[0] : blocks;

        tags.clear();
        for (HuskyLens.Block block : lastBlocks) {
            if (block != null) {
                tags.add(new TagSighting(block));
            }
        }
        return !tags.isEmpty();
    }

    public List<TagSighting> getTags() {
        return Collections.unmodifiableList(tags);
    }

    public HuskyLens.Block[] getRawBlocks() {
        return lastBlocks;
    }
}
