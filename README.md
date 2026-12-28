# VICE with WiC64 `%auth`

Test build of the [VICE](https://vice-emu.sourceforge.io/) C64 emulator with
the WiC64 features of firmware 2.2.0 that the official VICE release does not
have yet:

- `%auth` in HTTP URLs
- command `$33` `WIC64_GET_AUTH` for TCP connections

It is meant for the wic64.net team and for developers who want to test their
C64 programs and servers with `%auth` without real hardware, until the
official VICE release supports it. Not an official VICE release.

## Download

| System | File |
|---|---|
| Windows (64 bit) | [vice-wic64auth-windows-x86_64.zip](https://github.com/schorsch3000/VICE/releases/latest/download/vice-wic64auth-windows-x86_64.zip) |
| Linux, single file | [vice-wic64auth-x64sc-x86_64.AppImage](https://github.com/schorsch3000/VICE/releases/latest/download/vice-wic64auth-x64sc-x86_64.AppImage) |
| Linux, all emulators | [vice-wic64auth-linux-x86_64.tar.gz](https://github.com/schorsch3000/VICE/releases/latest/download/vice-wic64auth-linux-x86_64.tar.gz) |

These links always point to the newest build. Build details and history are
on the [release page](https://github.com/schorsch3000/VICE/releases/latest).

- **Windows:** unzip, run `bin\x64sc.exe`.
- **Linux AppImage:** `chmod +x vice-wic64auth-x64sc-x86_64.AppImage`, then
  run it. Starts the C64 emulator (x64sc).
- **Linux tarball:** unpack anywhere, run `./x64sc` (or `./x128`, `./xvic`,
  ...) in the unpacked folder. Uses GTK3, curl, GLEW and PulseAudio from the
  system.

The Linux builds need glibc 2.39 or newer (Debian 13, Ubuntu 24.04, current
Fedora and Arch).

## Using `%auth`

1. Enable the WiC64: *Preferences → Settings... → Peripheral devices →
   Userport devices → WiC64*.
2. Log in at wic64.net with the emulated WiC64, as on real hardware. The
   WiC64 receives its auth key there.
3. Save the settings (*Preferences → Save settings*, or tick *Save settings
   on exit* at the bottom of the settings dialog). Otherwise the key is lost
   when VICE quits and you have to log in again.

Keep the emulated MAC address unchanged after logging in: the key belongs to
the user and the MAC, a different MAC results in `bad_signature`.

The auth key, user id and pinned host are stored in the settings
`WIC64AuthKey`, `WIC64AuthUser` and `WIC64AuthHost`, and can also be given on
the command line with `-wic64authkey`, `-wic64authuser` and `-wic64authhost`.
A WiC64 factory reset (`-wic64reset`) clears them.

This build uses the same settings file as an installed VICE. To keep them
apart, start it with `-config <file>`.

## Source

The changes are on the branch
[`wic64-auth`](https://github.com/schorsch3000/VICE/tree/wic64-auth), on top of
VICE trunk (3.11 development version), and are offered to the VICE team for
the next official release. Everything else is unchanged VICE, from the
[official VICE git mirror](https://github.com/VICE-Team/svn-mirror).
