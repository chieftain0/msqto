# Sourced by the sparse_gslam_ros scripts: which graph SLAM to use, from $SLAM.
#   SLAM unset / original   the original sparse-gslam (Zhou et al., IROS 2022)
#   SLAM=somaslam           SoMaSLAM (Han et al., RA-L 2025): + soft Manhattan-world constraints
# Sets SLAM_REPO, SLAM_COMMIT, SLAM_IMAGE (Docker tag), SLAM_DEFAULT_CONFIG and SLAM_OUT
# (the results folder under logs/).
case "${SLAM:-original}" in
    original)
        SLAM_REPO=https://github.com/shiftlab-nanodrone/sparse-gslam.git; SLAM_COMMIT=c772618
        SLAM_IMAGE=msqto/sparse-gslam:c772618; SLAM_DEFAULT_CONFIG=sparse_gslam_ros/config/slam.yaml
        SLAM_OUT=gslam ;;
    somaslam)
        SLAM_REPO=https://github.com/ugrm/somaslam.git; SLAM_COMMIT=0d609e7
        SLAM_IMAGE=msqto/somaslam:0d609e7; SLAM_DEFAULT_CONFIG=sparse_gslam_ros/config/somaslam.yaml
        SLAM_OUT=somaslam ;;
    *) echo "SLAM must be original or somaslam, not '$SLAM'" >&2; exit 1 ;;
esac
export SLAM_OUT
