# ERUSB driver on Windows 11 — the permanent options, honestly

Status: documentation only. Nothing in this package changes any
Windows security setting, and no step here is automated. Any
change is Maysam's own decision, made at the laptop, after
reading the trade-offs. Researched 27 Dec 2026 for v40
(docs/v40-research.md, finding 6).

## The actual problem on this laptop

The ERUSB controller (USB\VID_09F1&PID_0007) is blocked with
**CM_PROB_UNSIGNED_DRIVER**: Intelitek's driver package carries
no Microsoft-accepted digital signature, and 64-bit Windows 11
refuses to load unsigned kernel drivers. This is separate from
Memory Integrity (HVCI), which is already OFF on this laptop.

## What Intelitek officially says

Intelitek helpdesk KB, "Er-4u or USB ASRS Driver won't go
on-line. Windows 10 or Windows 11" (helpdesk.intelitek.com):
the only vendor remedy is Core Isolation → Memory Integrity
OFF, then reboot. That fixes the HVCI conflict some labs hit.
It does **not** fix a signature block, Intelitek publishes no
signed driver update, and there is no vendor test-signing
guidance. Our laptop already has Memory Integrity off, so the
vendor's article is exhausted for our case.

## The options, in order of preference

### 1. One-boot disable (what we use now) — safest, temporary
Shift+Restart → Troubleshoot → Advanced options → Startup
Settings → Restart → **7** (Disable driver signature
enforcement). Works for that boot only; a normal reboot
restores full enforcement. Cost: repeat the dance each time
the laptop restarts before a robot session. Security impact:
none persists after the next normal boot.

### 2. Test-signing mode + self-signed driver — persistent, real trade-offs
The route driver-development labs use:
1. Create a self-signed test certificate (makecert / New-
   SelfSignedCertificate) and sign the ERUSB .sys/.cat with
   it (signtool), adding the certificate to the Trusted Root
   and Trusted Publishers stores.
2. Elevated prompt: `bcdedit /set testsigning on`, reboot.
   (Requires Secure Boot OFF in UEFI — Secure Boot policy
   overrides bcdedit; the desktop shows a "Test Mode"
   watermark while enabled.)
Honest caveats, all verified against Microsoft-documentation-
based sources in the v40 sweep:
- **Test mode does NOT load a completely unsigned driver.**
  The driver must carry a (test) signature chained to a
  certificate in the machine's stores — step 1 is not
  optional.
- While test-signing is on, ANY test-signed driver can load,
  not just this one: the machine's kernel trust bar is
  lowered for as long as it stays on. This is a standing
  security reduction on a laptop that also holds personal
  accounts — weigh it against option 1's inconvenience.
- `bcdedit /set nointegritychecks on` is the older blunt
  variant; on current Windows 11 builds it is deprecated and
  is blocked outright while Secure Boot is enabled. Not
  recommended.
- Reverting is `bcdedit /set testsigning off` + reboot (+
  re-enable Secure Boot).

### 3. A dedicated offline machine / VM — cleanest long-term
A cheap second-hand Windows laptop (or this one, kept
offline) whose only job is the robot: driver workarounds on a
machine with no personal accounts and no network exposure
carry a fraction of the risk. A VM does NOT help by itself —
USBC.dll still needs the physical USB device passed through
and the same unsigned driver loaded in the guest.

## Recommendation (unchanged from v35-v39)

Stay on option 1 (one-boot) until the robot work justifies a
dedicated machine (option 3). Option 2 works, but only as a
deliberate, informed trade — never as a background "fix" any
tool applies for you.
