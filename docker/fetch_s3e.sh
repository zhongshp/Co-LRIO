#!/usr/bin/env bash
# Download one S3E sequence (bag + ground truth) from the authors' Hugging Face dataset.
#   fetch_s3e.sh <SEQ> <DATA_DIR>   e.g. fetch_s3e.sh S3E_Playground_3 /data   (S3Ev2, 1.8 GB)
#                                        fetch_s3e.sh S3E_Playground_2 /data   (S3Ev1, 6.7 GB, in the paper's Table II)
set -eu
SEQ=$1; DIR=$2
case "$SEQ" in
  S3E_Playground_3|S3E_Campus_Road_2|S3E_Campus_Road_3|S3E_Library_2|S3E_Square_3|S3E_Tunnel_1) V=S3Ev2 ;;
  *) V=S3Ev1 ;;
esac
BASE=https://huggingface.co/datasets/PengYu-Team/S3E/resolve/main/$V/$SEQ
mkdir -p "$DIR/$SEQ"; cd "$DIR/$SEQ"
for f in metadata.yaml alpha_gt.txt bob_gt.txt carol_gt.txt $SEQ.db3; do
  [ -s "$f" ] || { echo "[fetch] $BASE/$f"; wget -q --show-progress -O "$f.part" "$BASE/$f" && mv "$f.part" "$f"; }
done
