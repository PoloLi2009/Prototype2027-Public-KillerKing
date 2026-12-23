package org.firstinspires.ftc.teamcode.subsystems.vision;

import java.util.Optional;

public enum CellCluster {
    // Ground projection of the front opening's area centroid at the raised 30-degree stop.
    // Positions use the KillerKing Pinpoint field frame, in inches.
    RED_OPPOSITE_AUDIENCE(Alliance.RED, 30, 33, 0, 59.258359, 88.450329),
    RED_AUDIENCE(Alliance.RED, 34, 37, 1, 59.258359, 55.549671),
    BLUE_AUDIENCE(Alliance.BLUE, 38, 41, 2, 84.758359, 55.549671),
    BLUE_OPPOSITE_AUDIENCE(Alliance.BLUE, 42, 45, 3, 84.758359, 88.450329);

    private final Alliance alliance;
    private final int firstTagId;
    private final int lastTagId;
    private final int tuningIndex;
    private final double targetXInches;
    private final double targetYInches;

    CellCluster(Alliance alliance, int firstTagId, int lastTagId, int tuningIndex,
                double targetXInches, double targetYInches) {
        this.alliance = alliance;
        this.firstTagId = firstTagId;
        this.lastTagId = lastTagId;
        this.tuningIndex = tuningIndex;
        this.targetXInches = targetXInches;
        this.targetYInches = targetYInches;
    }

    public double getTargetXInches() { return targetXInches; }
    public double getTargetYInches() { return targetYInches; }
    public boolean isAudienceSide() { return this == RED_AUDIENCE || this == BLUE_AUDIENCE; }

    public boolean isForAlliance(Alliance requestedAlliance) {
        return alliance == requestedAlliance;
    }

    public boolean contains(int tagId) {
        return tagId >= firstTagId && tagId <= lastTagId;
    }

    public int getTuningIndex() {
        return tuningIndex;
    }

    public static Optional<CellCluster> forFieldX(Alliance alliance, double fieldXInches) {
        if (alliance == null || !Double.isFinite(fieldXInches)) {
            return Optional.empty();
        }
        return Optional.of(forSide(alliance, fieldXInches >= 0.0));
    }

    public static CellCluster forSide(Alliance alliance, boolean audience) {
        if (alliance == Alliance.RED) {
            return audience ? RED_AUDIENCE : RED_OPPOSITE_AUDIENCE;
        }
        return audience ? BLUE_AUDIENCE : BLUE_OPPOSITE_AUDIENCE;
    }

    public static Optional<CellCluster> forTagId(int tagId) {
        for (CellCluster cluster : values()) {
            if (cluster.contains(tagId)) {
                return Optional.of(cluster);
            }
        }
        return Optional.empty();
    }
}
