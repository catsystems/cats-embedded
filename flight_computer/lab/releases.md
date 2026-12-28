# Vega release references

The offline [manifest](releases.json) covers ten firmware assets in the [official CATS releases](https://github.com/catsystems/cats-embedded/releases) through [2026.12](https://github.com/catsystems/cats-embedded/releases/tag/2026.12). Each row identifies a distinct image by its byte count and SHA-256. The asset list preserves the GitHub tags, filenames and asset IDs. Observatory can compare a local production build without contacting GitHub.

The firmware version and the release tag can differ. Six releases carry exactly the same 234,776-byte Vega 3.0.2 image, including the original [v3.0.2](https://github.com/catsystems/cats-embedded/releases/tag/v3.0.2) asset and all five 2026 releases in this snapshot. The EuRoC 3.0.1 image differs from ordinary 3.0.1. The 3.0.0-RC2 entry is a prerelease. The v2.0.0 release has no downloadable Vega binary.

## Interpretation

The comparison uses the entire raw production application BIN, without padding or trimming. A complete flash backup also contains unused sectors and possibly older data. A replay image, trace image or ELF has a different purpose and layout.

The signed size difference is the local byte count minus the published byte count. A zero difference alone cannot establish a match. A different compiler, dependency or source revision can change the image without changing the version string. Use the separate clean-build comparison in `check.sh` to establish whether adding the lab changed the production image at the same source revision and toolchain.

## Recheck or extend the snapshot

Use the [official GitHub release metadata](https://api.github.com/repos/catsystems/cats-embedded/releases?per_page=100) and the browser download URL for each Vega asset. Check that its tag, name and asset ID agree with the manifest. The 2026 releases include a GitHub digest. Legacy releases omit it. The initial snapshot was checked against the bytes of all ten downloads, including the older assets. A matching hash identifies the pinned bytes and does not independently authenticate the publisher.

To check an already downloaded image from the `flight_computer` directory, run

```sh
python3 lab/releases.py flight_computer-3.0.2.bin --expect 2026.12
```

`--expect` accepts a firmware version or tag. It returns exit status 0 on a match, 1 for a different image and 2 on invalid input. Omit it to report comparisons against all images, including expected differences in a development build.

For new releases, verify the actual firmware version and board identity inside the downloaded file. Compare its byte count and SHA-256 against the published metadata where available. Add an alias only when the entire image matches an existing entry. Keep different images separate, even when a firmware version is reused. Update the check date after verification. Keep the manifest in newest-first order and run `lab/tests/releases/run.sh`.
