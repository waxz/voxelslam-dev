# run.sh CONFIG REC BAGS RIG TAG [flags]: one recording, memory capped
cd "$(dirname "$0")"; c=$1; r=$2; b=$3; rig=$4; t=$5; shift 5
systemd-run --user --quiet --pipe --wait --collect -p MemoryMax=${MEM:-9G} -p MemorySwapMax=0 $PWD/build/voxelslam_bag $b --config $PWD/config/$c.yaml --rig $rig --out $PWD/out/${r}_$t "$@" > out/${r}_$t.log 2> out/${r}_$t.err
echo "$r $t exit $? $(tail -1 out/${r}_$t.err)"
