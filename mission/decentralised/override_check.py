#!/usr/bin/env python3
"""
Ground check of the manual-override watchdog. Never arms, never moves anything.

  Real drone, props OFF or on the ground:   export SWARM_REAL_HW=1 ; python3 override_check.py
  Sim (with rc_inject.py running):          python3 override_check.py

It connects to MAVROS and shows, live:
  * how fast rc/in arrives, and the current value of channels 1-10
  * which channel is the flight-mode switch (read from the FCU parameter FLTMODE_CH)
  * whether takeoff() would be ALLOWED to arm right now (the pre-arm RC check), and why not
  * a private copy of the watchdog, running exactly like in flight. Move a stick, flip a switch,
    change the flight mode, or switch the transmitter off, and it prints WOULD TRIGGER with the
    reason and what the real drone would do. It then re-baselines once the sticks rest again.

Use it before every flight day, and always after changing the transmitter or FCU setup.
"""
import argparse
import os
import sys
import time

from swarm.drone_api_new import Drone, OverrideConfig, OverrideMonitor

WOULD_DO = {
    "pilot_input": "switch to LOITER (handover)",
    "mode_switch": "send nothing; the pilot's mode stays",
    "mode_change": "send nothing; that mode stays",
    "rc_lost": "command LAND",
    "fcu_link": "nothing can be sent; the FCU's own failsafe applies",
}


def parse_args():
    p = argparse.ArgumentParser(description="Ground check of the override watchdog (never arms)")
    p.add_argument("--name", default="drone0", help="Drone namespace (default drone0)")
    p.add_argument("--mode-channel", type=int, default=None, help="OPTIONAL: also watch this RC channel as the flight-mode switch (the mode itself is always watched)")
    return p.parse_args()


def main():
    args = parse_args()
    cfg = OverrideConfig(mode_channel=args.mode_channel)
    drone = Drone(args.name, share=False, override=cfg)
    fired = []                                        # (time, kind, text)
    try:
        drone.connect()
        mon = OverrideMonitor(drone.override_cfg)     # a PRIVATE copy: never touches the drone's real watchdog
        last_t = 0.0
        watching = []
        print("\033[H\033[J", end="")
        while True:
            now = time.monotonic()
            st = drone.state
            res = drone.prearm_report()
            trg = None

            for t, ch in drone.rc_snapshot():         # feed every new sample, not just one per screen refresh
                if t > last_t:
                    last_t = t
                    trg = trg or mon.on_rc(ch, t)
            trg = trg or mon.on_state(st.mode, bool(st.connected), bool(st.armed), now) or mon.tick(now)

            if trg is not None:
                fired.append((time.strftime("%H:%M:%S"), trg.kind, trg.text))
                mon = OverrideMonitor(drone.override_cfg)       # fresh; re-activates when the pre-arm check passes again
            elif not mon.active and res.ok:
                mon.activate(res.baseline, res.watch, drone.mode_channel, st.mode, now)
                watching = list(res.watch)

            window = drone.rc_snapshot(1.5)
            span = window[-1][0] - window[0][0] if len(window) > 1 else 0.0
            rate = (len(window) - 1) / span if span > 0 else 0.0
            last = window[-1][1] if window else ()

            out = ["override_check  (never arms; Ctrl+C quits)", ""]
            out.append(f"FCU:  connected={bool(st.connected)}  mode={st.mode or '?'}  armed={bool(st.armed)}")
            out.append(f"RC :  {rate:5.1f} Hz   " + (" ".join(f"{v:4d}" for v in last[:10]) if last else "NO RC DATA"))
            out.append("      " + "       " + " ".join(f"ch{i + 1:<2d}" for i in range(min(10, len(last)))))
            out.append(f"Flight-mode switch channel: ch{drone.mode_channel} (extra watch)" if drone.mode_channel else
                       "Flight-mode changes: watched through MAVROS /state (no mode channel needed)")
            out.append("")
            out.append("takeoff() would " + ("be ALLOWED to arm" if res.ok else "REFUSE to arm") + ":")
            out += [f"   {line}" for line in res.lines]
            out.append("")
            out.append("watchdog: " + (f"ACTIVE on ch{','.join(map(str, watching))}" if mon.active
                                      else "waiting for a good pre-arm check"))
            out.append("")
            out.append("WOULD TRIGGER (most recent last):")
            for ts, kind, text in fired[-8:] or [("", "-", "(nothing yet: move a stick or flip a switch)")]:
                out.append(f"   {ts} {kind:11s} {text}" + (f"   -> {WOULD_DO.get(kind, '')}" if ts else ""))
            sys.stdout.write("\033[H\033[J" + "\n".join(out) + "\n")
            sys.stdout.flush()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        drone.close()


if __name__ == "__main__":
    main()