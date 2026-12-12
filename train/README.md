# Training handoff

For the 50 Hz grip controller, see [v2 training and restart instructions](../docs/v2.md#colab-handoff). This uses a separate native CPU job.

Start from a clean checkout of [Fri2-Research](https://github.com/rickyegl/Fri2-Research) on the machine that already has Colab access. The [official CLI](https://github.com/googlecolab/google-colab-cli) handles authentication. The runner uploads a small allowlist of training files and only the specified dataset. It allocates a fresh L4, downloads outputs to an ignored archive, then stops the session on exit. An interrupted network connection may require checking `colab sessions` and stopping an orphaned session.

For the dual-arm contact benchmark, follow the [Colab agent handoff](../docs/physics.md#colab-agent-handoff). It uses a separate simulation runner.

For GPU simulation, use [the experimental L4 runner](../docs/warp.md#colab-agent). It downloads diagnostics before reporting a failed comparison.

For the manipulation policy, use [the native grasp training pipeline](../docs/grip.md). This is a separate job from the synthetic ranker smoke test and the experimental Warp diagnostic.

## Infrastructure check

```bash
uv tool install google-colab-cli
colab sessions
bash train/colab.sh smoke
```

This trains a 10 → 32 → 1 ranker with CuPy on fabricated records. Discard the smoke weights. The local CPU equivalent is below.

```bash
mkdir -p local
python3 -m train.smoke local/fixture.csv
python3 -m train.rank local/fixture.csv --out local/smoke
python3 -m homebot.replay --ranker local/smoke/rank.npz
```

## Segmentation job

Place approved, anonymized data under `datasets/seg/`. Use one UTF-8 class name per line in names.txt. Exact spellings for known targets appear in [grasp.py](../homebot/grasp.py). Extra part classes may be used for contact masks. Provide images/{train,val,test} with JPEG or PNG files and labels/{train,val,test} with corresponding stem.txt files. Each line contains a zero-based class followed by at least three normalized x y pairs. Avoid any images of spectators. Keep all frames from one recording, room layout and package instance in the same split. The loader rejects byte-identical duplicates across splits.

```bash
bash train/colab.sh segment
```

This fine-tunes YOLO11n-seg at 512 pixels from pretrained weights, evaluates holdout mask mAP, and exports static batch-one ONNX opset 13. Check missing labels and per-class failures. Rebuild TensorRT engines on the Xavier with its installed runtime. Validate mask alignment on saved frames against the original model and profile end-to-end latency before integration. Do not copy an L4 engine across devices.

## Outcome job

Provide datasets/trials.csv with the exact feature order below.

```csv
layout,split,width,height,fill,reach,reserve,confidence,radial,is_thin,is_soft,is_rim,ok
```

Use the features from the selected candidate in each transfer result. Use an anonymous layout ID and one of train, val or test. Label 1 only after a correct, first-try, stable delivery. Include misses as 0. Track abstentions separately and never label an unexecuted alternative as a success or a failed physical pick. Each split needs both outcomes. Include different objects, poses and shelf depths. Keep a final unseen competition-style set outside iteration.

```bash
bash train/colab.sh rank
```

The selected checkpoint minimizes validation Brier score. Compare test Brier to the training base-rate predictor, then run matched full-task trials against the heuristic. A lower Brier score alone is insufficient to promote a policy. Report clean runs over all starts, drops, misses, latency percentiles and correctly placed items per total elapsed minute. Keep test splits fixed between variants.

## Return contract

Keep weights, input data and the environment dump in private artifact storage. For each run record the source commit, anonymized dataset revision, split counts, accelerator, elapsed time, metrics and SHA-256 of the exported file. Submit only sanitized reports and source changes on a training branch for review. Do not put credentials or direct download URLs with access tokens in commits. Never deploy automatically to a physical robot.

## Colab environment and recovery

The physics, grip, v2 and Warp launchers package a shared bootstrap helper. If the runtime lacks ensurepip they use uv with a seeded environment. A final fallback uses host pip with --python to install pip in a new environment. Keep the helper and launcher at the same committed revision.

Grip and v2 publish an incomplete recovery ZIP at stage boundaries and about once per minute during training. A connection failure triggers a download attempt before session cleanup. An incomplete ZIP fails verification by design. If present, extract training/checkpoint.npz for a v2 resume. Recovery requires the session and download connection to remain available. Warp refreshes its diagnostic archive between steps and tracks GPU and host memory. The [L4 diagnostic](https://github.com/rickyegl/Fri2-Research/tree/benchmark/l4-dual-xarm6-warp/benchmarks/l4-warp) still fails physics parity.
