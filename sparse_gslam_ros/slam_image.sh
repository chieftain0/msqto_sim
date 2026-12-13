# Sourced by the sparse_gslam_ros scripts: the graph SLAM image to use.
#   SLAM unset / original   the original sparse-gslam (Zhou et al., IROS 2022)
# (SoMaSLAM, Han et al. RA-L 2025, was a second option here until December 2026; it was
# tested and not adopted: archive/somaslam/README.md.)
# Sets SLAM_REPO, SLAM_COMMIT, SLAM_IMAGE (Docker tag), SLAM_DEFAULT_CONFIG and SLAM_OUT
# (the results folder under logs/).
case "${SLAM:-original}" in
    original)
        SLAM_REPO=https://github.com/shiftlab-nanodrone/sparse-gslam.git; SLAM_COMMIT=c772618
        SLAM_IMAGE=msqto/sparse-gslam:c772618; SLAM_DEFAULT_CONFIG=sparse_gslam_ros/config/slam.yaml
        SLAM_OUT=gslam ;;
    *) echo "SLAM must be original (SoMaSLAM is archived), not '$SLAM'" >&2; exit 1 ;;
esac
export SLAM_OUT
