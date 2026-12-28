# Offline thrust curves

[Motor snapshot v1](motors.json) contains ten certification-derived simulator curves covering classes H through O. The [ThrustCurve.org API](https://www.thrustcurve.org/info/api.html) identified all selected files as certification-source (`cert`) and public domain (`PD`) on 2026-12-25. The links below point to the exact simulator files. Each motor's diameter, loaded mass, propellant mass, certification organization and reference impulse come from the corresponding motor record. The public CATS recordings do not identify motors, so these are representative choices.

| Simulator file | Format | Curve end (s) | Integrated (N·s) | Reference (N·s) | Difference |
| --- | --- | ---: | ---: | ---: | ---: |
| [Cesaroni 217H135-12A](https://www.thrustcurve.org/simfiles/5f4294d20002e90000000736/) | RASP | 1.676 | 217.21 | 216.7 | +0.23% |
| [Cesaroni 382I243-13A](https://www.thrustcurve.org/simfiles/5f4294d20002e90000000739/) | RASP | 1.692 | 384.19 | 381.7 | +0.65% |
| [Cesaroni 654J316-17A](https://www.thrustcurve.org/simfiles/5f4294d20002e9000000079f/) | RASP | 2.184 | 653.90 | 654.3 | -0.06% |
| [Cesaroni 2330K2000-P](https://www.thrustcurve.org/simfiles/5f4294d20002e900000007cd/) | RASP | 1.191 | 2331.49 | 2329.9 | +0.07% |
| [Cesaroni 2856L910-P](https://www.thrustcurve.org/simfiles/5f4294d20002e900000007c8/) | RASP | 3.262 | 2869.19 | 2856.1 | +0.46% |
| [Cesaroni 5604M1830-P](https://www.thrustcurve.org/simfiles/5f4294d20002e900000007b9/) | RockSim | 3.165 | 5586.38 | 5603.7 | -0.31% |
| [Cesaroni 9977M2245-P](https://www.thrustcurve.org/simfiles/5f4294d20002e900000007b5/) | RASP | 4.371 | 9978.32 | 9976.7 | +0.02% |
| [Cesaroni 16803N1560-P](https://www.thrustcurve.org/simfiles/5f4294d20002e90000000806/) | RockSim | 10.823 | 16805.48 | 16803.0 | +0.01% |
| [Cesaroni 21062O3400-P](https://www.thrustcurve.org/simfiles/5f4294d20002e900000007c0/) | RASP | 6.322 | 21041.01 | 21062.2 | -0.10% |
| [AeroTech O6000W](https://www.thrustcurve.org/simfiles/656e92ee7f1a4b00027f15ad/) | RASP | 6.828 | 39687.21 | 39620.0 | +0.17% |

The API's `download` endpoint supplies pairs of seconds and newtons via `data=samples`. For files with an implicit origin we prepend a zero sample at ignition. The remaining points are unchanged. `burn_s` is the last sample's time, which includes tail-off. `peak_n` is the sampled maximum. `impulse_ns` is the trapezoidal integral of the samples. Differences from certification figures reflect the limited resolution of these simulator files. The comparison checks data fidelity only.

Run `flight_computer/lab/tests/motors/run.sh` for offline checks of the snapshot digest, unique IDs, masses, endpoints, sample order, peak thrust and impulse. Each selected curve must integrate within 1% of the reference impulse.

An explicit `--online` rechecks all samples and metadata against the published sources. It makes two API calls, never writes data and is separate from normal builds, tests and simulations. For intentional updates, review any changed samples and license, bump the snapshot version and refresh the validation report before replacing the digest.
