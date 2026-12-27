# Remote access setup — Tailscale + Windows OpenSSH
# راه‌اندازی دسترسی از راه دور

Purpose: Muse writes the code AND runs it on Maysam's
laptop over SSH, while Maysam only observes physically.
Until this setup is done, sessions run the way they always
have (Maysam pastes the commands himself).

هدف: موس کد را می‌نویسد و خودش روی لپ‌تاپ اجرا می‌کند؛
کاربر فقط فیزیکی ناظر است، دستش روی دکمه توقف اضطراری.

> **Standing safety rule / قانون همیشگی ایمنی**
> For ANY robot motion, Maysam is physically present,
> the area is clear, Scorbase is closed, and his hand is
> on the red emergency stop. Remote operation changes who
> types — it never changes who owns safety.
> برای هر حرکت ربات، کاربر باید فیزیکی حاضر باشد و دستش
> روی دکمه قرمز باشد.

---

## Step 1 — Tailscale on the laptop / نصب Tailscale روی لپ‌تاپ

1. On the laptop, download Tailscale for Windows from
   https://tailscale.com/download and install it.
2. Sign in with the same account Maysam uses for his
   tailnet (Google/Microsoft/GitHub — whichever he picks;
   keep it consistent).
3. Confirm the laptop shows as a device in the Tailscale
   admin console (https://login.tailscale.com/admin/machines).
4. Leave Tailscale running (it starts with Windows).

Muse's side: Muse joins the same tailnet from its VM
with `/opt/hatch/bin/tailscale up`. That prints an approval
link — only Maysam can approve it, in his Tailscale admin
console. The VM joins as a client only: it accepts no
incoming connections and routes no traffic.

## Step 2 — OpenSSH Server on Windows / فعال‌کردن OpenSSH در ویندوز

On the laptop (once):

1. Settings → Apps → Optional features → "Add a feature"
   → **OpenSSH Server** → Install.
2. Open Services (services.msc), find **OpenSSH SSH
   Server**, start it, and set Startup type to
   **Automatic**.
3. Windows Firewall: the installer normally adds the rule
   "OpenSSH SSH Server (sshd)" for private networks. If
   SSH does not connect later, check this rule exists and
   is enabled.
4. The SSH user is the normal Windows account on the
   laptop (on this laptop the user folder is
   `C:\Users\Lenovo`). Sign-in uses that account's
   password (or an SSH key in
   `C:\Users\Lenovo\.ssh\authorized_keys` if one is set
   up later). The password is never shared in chat —
   key-based sign-in is the preferred long-term route and
   is set up interactively, not by sending secrets.

## Step 3 — How Muse connects / موس چطور وصل می‌شود

1. Muse checks the tailnet (`tailscale status`) and
   finds the laptop's tailnet address (100.x or its
   MagicDNS name).
2. Muse opens SSH to the laptop **through the Tailscale
   proxy** (the runtime proxy on port 3130, CONNECT to the
   laptop's tailnet address, port 22). The first request
   to that address needs Maysam's approval, which then
   covers that address for its selected lifetime.
3. First command is always the no-motion check:

   ```powershell
   cd C:\Users\Lenovo\Desktop\scorbot-er4u-api
   py -3.11 -u hand\jog_record.py --check
   ```

   `--check` prints versions, paths, the saved points and
   the calibration state and exits. It never starts the
   bridge and never connects to the robot.
4. Only after a clean `--check`, and with Maysam present
   at the robot, a motion session runs through the
   wrapper (which cds to the package root and forces
   unbuffered output + homing at 100%):

   ```powershell
   .\hand\remote_run.ps1 --script cmds.txt
   ```

   Muse can copy a command file to the laptop first
   (scp through the same proxy) and then run it with
   `--script`. Script commands run one at a time after
   READY, echoed as `SCRIPT> <cmd>`; the script aborts on
   SETTLE FAIL, COLLISION, or any bridge error line, and
   prints the final position at the end.

## What Muse can and cannot do / موس چه کارهایی می‌تواند و نمی‌تواند

Can:
- Copy/extract new package versions onto the laptop,
  verify exe sizes, run `--check`.
- Start jog_record (interactive or `--script`), watch the
  `[live]` stream, read `session_log.txt`, and review the
  full trace afterwards.
- Answer sub-prompts live on the SSH channel (e.g. the
  calib `touch` confirmation reads real stdin).

Cannot:
- Move the robot unless Maysam is physically present —
  see the safety rule above. No exceptions.
- See or drive the Windows desktop, Scorbase, or TIA
  Portal. SSH is a command shell only.
- Connect at all before Step 1 + Step 2 are done and the
  tailnet approval has been given.

## Notes / نکته‌ها

- Script aborts are strict on purpose: even a *tolerated*
  bridge error line (for example a 911 that the bridge
  retries successfully) aborts a script, so a scripted
  session never continues past any irregularity. Re-run
  interactively to investigate.
- `session_log.txt` in the package root holds the full
  trace of every session, local or remote — send it to
  Muse after a run for review, as before.
- To cut access off: stop the OpenSSH SSH Server service,
  or remove Muse's device (`muse`) from the Tailscale
  admin console. Either one ends remote access
  immediately.
