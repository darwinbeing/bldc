# CI build of the firmware package for a bldc checkout that ships its own
# flake.nix (upstream master since "Version 8").
#
# It reuses upstream's `bldc-fw` package (pkgs/bldc.nix), so the toolchain
# (gcc-arm-embedded-14 from the pinned nixpkgs) and the build steps stay
# whatever upstream decides. On top of that it adds only what this fork's CI
# needs:
#
#   * every board (`make all_fw`), not just upstream's default general-purpose
#     image;
#   * the real git branch/commit in the firmware. The Nix sandbox has no .git,
#     so the Makefile's own `git rev-parse` would embed an empty hash plus a
#     bogus "-dirty" label;
#   * patch_makefile.py, which deletes each board's obj/lst/.dep right after
#     it is linked so that `all_fw` stays within a GitHub runner's disk.
#
# Usage, from the root of the bldc checkout (needs --impure for getFlake on a
# local path):
#
#   nix build -L --impure -f path/to/firmware.nix \
#     --argstr src "$PWD" --argstr branch master
#
# Pass `--arg boards '[ "60" "75_300" ]'` to build a subset instead.
{
  # Absolute path of the bldc git checkout to build.
  src,
  # Embedded in the firmware as GIT_BRANCH_NAME.
  branch ? "unknown",
  # "all", or a list of board names (Makefile `fw_*` targets minus "fw_").
  boards ? "all",
}:
let
  fw = builtins.getFlake "git+file://${src}";
  base = fw.packages.${builtins.currentSystem}.bldc-fw;

  # A clean checkout has `rev`; a modified one only `dirtyRev` (`<sha>-dirty`).
  commit = fw.rev or fw.dirtyRev or "unknown";
in
(base.override { fwBoards = boards; }).overrideAttrs (old: {
  # Upstream sets dontPatch; turn the phase back on just to run the hook.
  dontPatch = false;
  postPatch = (old.postPatch or "") + ''
    python3 ${./patch_makefile.py}
  '';

  # Variable assignments in MAKEFLAGS count as command-line overrides, for the
  # top-level make and every sub-make, so they beat make/tools.mk's
  # `git rev-parse` without having to copy upstream's buildPhase.
  MAKEFLAGS = "GIT_BRANCH_NAME=${branch} GIT_COMMIT_HASH=${commit} GIT_DIRTY_LABEL=";
})
