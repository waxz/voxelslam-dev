# all.sh: every recording, both settings, three runs, two at a time
cd "$(dirname "$0")"; B=/mnt/disk-1/datasets/lio/newer_college; H=~/datasets/newer_college_heldout; C=~/datasets/newer_college_cam; L=~/datasets/newer_college_cloister
for k in 1 2 3; do for c in newer_college hilti; do
echo "$c stairs $B/2021-07-01-10-40-50_0-stairs.bag $C/stairs.json $c.$k"
echo "$c quad-easy $B/quad-easy.bag $C/quad-easy.json $c.$k"
echo "$c quad-medium $H/2021-07-01-11-31-35_0-quad-medium.bag $C/quad-medium.json $c.$k"
echo "$c quad-hard $H/2021-07-01-11-35-14_0-quad-hard.bag $C/quad-hard.json $c.$k"
echo "$c math-hard $B/2021-04-07-13-58-54_0-math-hard.bag,$B/2021-04-07-14-02-18_1-math-hard.bag $C/math-hard.json $c.$k"
echo "$c cloister $L/2021-12-02-10-15-59_0-cloister.bag,$L/2021-12-02-10-19-05_1-cloister.bag $L/cloister.json $c.$k"
done; done | MEM=9G xargs -P 2 -L 1 bash run.sh > out/all.txt 2>&1; echo done >> out/all.txt
