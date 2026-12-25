"""The first program on the sealed onboard side (P10-M4A). It starts the DDS agent and `start.py`, as a board's boot would.

  inside.py '{"mode": "sitl", "rehearse": null}'

It has no permission of its own and adds none. Its standard input is the only way in: the line `stop` ends the runtime in
order, and the end of the input also ends the agent and this program. Everything it notices goes to /records/side.jsonl, with
the monotonic time that both sides share. If the agent or this program ends, the whole side ends.
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time

AGENT = ["/agent/MicroXRCEAgent", "udp4", "-p", "8888", "-v", "4"]
STOP_S = 80  # start.py gives its processes 70 s


def main():
    wanted = json.loads(sys.argv[1])
    os.umask(0o077)
    events = open("/records/side.jsonl", "a", buffering=1)

    def say(event, **facts):
        events.write(json.dumps({"event": event, "monotonic_s": time.monotonic(), **facts}) + "\n")

    orders = []

    def listen():
        for line in sys.stdin:
            orders.append(line.strip())
        orders.append("end")

    def end(name, process, limit):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            code = process.wait(limit)
        except subprocess.TimeoutExpired:
            process.kill()
            code = process.wait()
        say(name + "_ended", exit_code=code, asked=True)
        return code

    say("side_started", network=[line.split(":")[0].strip() for line in open("/proc/net/dev") if ":" in line])
    log = lambda name: open("/records/" + name + ".log", "x")
    agent = subprocess.Popen(AGENT, stdout=log("agent"), stderr=subprocess.STDOUT, start_new_session=True,
                             env={**os.environ, "LD_LIBRARY_PATH": "/agent/lib:" + os.environ["LD_LIBRARY_PATH"]})
    say("agent_started")
    command = [sys.executable, "start.py", "--mode", wanted["mode"], "--config", "configs/%s.json" % wanted["mode"],
               "--records", "/records/runtime"]
    if wanted.get("rehearse"):
        command += ["--rehearse", str(wanted["rehearse"])]
    runtime = subprocess.Popen(command, cwd="/runtime/onboard", stdout=log("runtime"), stderr=subprocess.STDOUT, start_new_session=True)
    say("runtime_started")
    threading.Thread(target=listen, daemon=True).start()
    running = True
    while "end" not in orders:
        if running and runtime.poll() is not None:
            running = False
            say("runtime_ended", exit_code=runtime.returncode, asked=False)
        if running and "stop" in orders:
            running = False
            end("runtime", runtime, STOP_S)
        if agent.poll() is not None:
            say("agent_ended", exit_code=agent.returncode, asked=False)
            break
        time.sleep(0.02)
    if running:
        end("runtime", runtime, STOP_S)
    code = agent.returncode if agent.poll() is not None else end("agent", agent, 10)
    say("side_ended")
    return 0 if code == 0 and "end" in orders else 1


if __name__ == "__main__":
    raise SystemExit(main())
