# ARM64 check of the numbers, step 1 (scope amendment §3.4). NOT RUN YET: it downloads files and needs the operator's permission.
#
#   python3 onboard/tools/package.py build --out /tmp/runtime
#   docker build --platform linux/arm64 -f onboard/arm64/Dockerfile -t gwm-onboard-arm64 /tmp/runtime
#   docker run --rm --platform linux/arm64 --network none --cap-drop ALL --read-only --tmpfs /tmp \
#          -v RUN_DIR:/runs/RUN:ro gwm-onboard-arm64 /runs/RUN
#
# On a PC the processor is emulated. The result says whether the packages install, whether the code starts, and whether NumPy
# gives the same digits. It says nothing about speed, and it is not a result on a real board.
FROM ubuntu:24.04
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3 python3-numpy libblas3 liblapack3 \
 && rm -rf /var/lib/apt/lists/*
COPY . /runtime
WORKDIR /runtime/onboard
ENV PYTHONDONTWRITEBYTECODE=1
USER nobody
ENTRYPOINT ["python3", "-m", "gwm_onboard.replay"]
