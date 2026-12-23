# ADR 0007: Robot web server — TLS from a constrained team CA, MCP and log management in Rust

## Status

Accepted.

- **The server is in this repository**, in `aos/network/robot_server`. See "Not built yet" for what is missing.
- **`/logs`** is `aos/network/robot_server/logs.rs`, with `frc/logs:log_manager` reading inside logs, the log page (`frc/logs/www`, the vision page's Logs tab), and `logs_server`, the same routes on a laptop. See `frc/logs/README.md`.
- **The certificate scripts are in [meta-tvs](https://github.com/RealtimeRoboticsGroup/meta-tvs)**, which builds the robot's image.

## Context

Students connect to the robot from their own laptops. They use the plotting and field pages from `web_proxy`, the camera pages from `frc/image_streamer`, and Foxglove. All of these used plain `http://` and `ws://`.

That doesn't work with the Foxglove web app. It is served over `https://`, and a page served over https can only open `wss://` connections. The browser also has to trust the server's certificate. Our own pages have the same problem once they are served over https.

An ssh tunnel to each robot works around this, but every student has to set it up every time.

It's hard to get a certificate that browsers trust, because of where robots run:

- Robots are found by `.local` names, like `orin-1868-1.local`. No public CA will issue a certificate for one, because nobody can prove that they own a `.local` name.
- Robots could have public names instead. But laptops have no internet at events, so they can't look those up.
- Laptops could trust a private CA. But a normal CA can vouch for any site, including `google.com`. Anyone who took its key from a robot could then impersonate any site to our students.
- Robots are renamed and reflashed often. Students shouldn't have to trust them again each time.

We also want two more things from the same server:

- **MCP**, so that an AI assistant can work with a running robot.
- **Log management**, to list, download and delete logs without ssh.

### Security

Anyone on the robot's network can already log in as root. The robot has ssh with a well-known password, and `pi` can use sudo without one. So the server doesn't add a login, and it doesn't try to stop someone on that network from impersonating a robot.

Two things do matter:

- **Trusting a robot must not put a laptop at risk anywhere else.** Even someone with root on the robot must not be able to impersonate any other site.
- **Other websites must not be able to control the robot.** A page from another site, open in a student's browser, can make requests to the robot.

## Decision

1. **A team CA signs the robots' certificates, and it can only vouch for robots.** It is limited to the names and addresses of one or more teams' robots.
2. **The CA's key is private, and is copied to each robot after flashing.** It isn't in the public image. On the robot, it doesn't need more protection than anything else.
3. **Each robot issues its own server certificate at boot.** So renaming or reflashing a robot doesn't change what laptops trust.
4. **A robot without the team CA makes its own CA**, limited to its own name and address. Laptops have to trust that one separately.
5. **Laptops trust the CA with a script that checks its limits first.** It refuses any CA that could vouch for something other than robots.
6. **One Rust server, `robot_server`, handles all https traffic.** It serves the pages, proxies websockets, and has `/api`, `/mcp` and `/logs`.
7. **The server runs tokio on its AOS event loop's thread.** See ADR 0008.
8. **Pages and assistants can only send on channels that the robot's configuration lists.** This prevents mistakes. It isn't a defense against someone on the robot's network.
9. **C++ converts between flatbuffers and JSON.** Rust calls it through the C API.
10. **WebRTC stays in `web_proxy`, in C++.** `robot_server` only proxies the websocket that sets up the connection.

## Design

### The team CA

`make_team_ca.sh` makes the CA once, on a computer that you trust. For example, `make_team_ca.sh frc1868 ~/robot-ca 1868 9968 9969` makes one for three teams. It lasts 20 years. These are its limits:

```
basicConstraints = critical, CA:TRUE, pathlen:0
keyUsage         = critical, keyCertSign, cRLSign
extendedKeyUsage = serverAuth
nameConstraints  = critical,
                   permitted;DNS:orin-1868-0.local, ... permitted;DNS:orin-1868-9.local,
                   permitted;IP:10.18.68.0/255.255.255.0,
                   (the same for each other team),
                   excluded;IP:::/::
```

- **Names:** `orin-<team>-0.local` to `orin-<team>-9.local`. Name constraints don't support wildcards inside of a name, so all ten are listed.
- **Addresses:** `10.TE.AM.0/24` for each team, and no IPv6 addresses.
- **Uses:** only TLS servers. Name constraints don't cover certificates for email or code signing, so `extendedKeyUsage` rules those out.
- **No other CAs:** `pathlen:0` means that it can't sign another CA.

The name constraints are critical, so software that doesn't understand them has to reject the certificate instead of ignoring them.

### On the robot

`install_team_ca.sh pi@orin-1868-1.local ~/robot-ca` copies the CA to a robot after flashing. `aos_make_tls_cert` then issues the server certificate. It runs at every boot, before AOS starts, and after `change_hostname.sh` renames the robot.

These files are in `/etc/aos/tls`:

| File | Contents |
| --- | --- |
| `ca.crt`, `ca.key` | The CA. Only root can read the key. |
| `team` or `name` | `team` exists if this is the team CA. Otherwise, `name` has the name and address that the robot's own CA is for. |
| `server.crt`, `server.key` | The server certificate, for `<hostname>.local` and eth0's address. `pi` can read the key. |
| `server-chain.crt` | The server certificate, and then the CA's. |

The server certificate lasts 397 days. macOS rejects ones that last more than 825. The script replaces it when it has less than 60 days left, or when it doesn't match the robot's name and address.

If the robot is given a name that the team CA doesn't cover, the script fails. A robot's own CA is replaced instead.

### Trusting the robots

Students run `trust_orin.py orin-1868-1` once on each laptop. It works on macOS, Linux and Windows, and only needs Python. It:

1. Downloads the CA from the robot.
2. Checks that the CA is limited to exactly the names, addresses and uses above, and that it covers this robot. It also accepts a robot's own CA, if that is limited to only that robot.
3. Shows the CA's fingerprint. For a team CA, it lists the teams, and asks before trusting it.
4. Installs the CA for browsers and Foxglove. On Linux, it also adds it to the system's store, for programs like curl and Claude Code.

The download can't be trusted yet, so someone on the network could replace the CA. The check means that they could only replace it with one that is limited to robots too.

Firefox on macOS and Windows also needs `security.enterprise_roots.enabled` to be set.

A browser can't tell an untrusted certificate from a server that it can't reach. So `robot_server` also serves a page over plain http, on port 80. If that page loads, but can't connect over https, then the certificate isn't trusted. The page explains how to run `trust_orin.py`, and keeps checking. Once https works, it goes to the page that the student asked for.

### The server

```
                       +---------------- robot_server, one thread ----------------+
 browser / Foxglove    |  tokio + LocalSet          ShmEventLoop's Aio             |
 / MCP client --TLS--> |  axum + rustls                                            |
                       |    /           static pages                              |
                       |    /ws         -> web_proxy                              |
                       |    /foxglove   -> Foxglove server                        |
                       |    --proxy     -> other websockets                       |
                       |    /api        read and send messages, as JSON           |
                       |    /mcp        tools for an AI assistant                 |
                       |    /logs       the robot's logs                          |
                       +----------------------------------------------------------+
```

Starter runs the server like any other AOS application. It isn't realtime, and nothing realtime waits for it. It starts as root to listen on ports 443 and 80. Then it switches to `pi` for good, before it does anything else.

Each feature is an `axum::Router`, so one can move to its own process later. A robot's own features stay out of `/aos`. They go in a program that is built on `robot_server`, like `frc/vision/server`.

#### Why Rust

- **It has good support for web servers.** There are well-maintained libraries for everything we need, and they work together: axum for HTTP and websockets, rustls for TLS, and the official library for MCP. There are libraries for WebRTC too, like webrtc-rs and str0m, so `web_proxy` could move to Rust later. The web server that we use in C++, seasocks, doesn't support TLS or MCP.
- **AOS already supports Rust.** Programs written in Rust can already use channels, timers and simulation.
- **It works well across platforms.** These libraries run on Linux, macOS and Windows, and so does AOS. What's left for Windows is running tokio on the event loop's thread. See ADR 0008.

Realtime code stays in C++.

#### `/api`

- `GET /api/channels` lists the channels.
- `GET /api/latest?name=…&type=…` returns a channel's latest message.
- `POST /api/send?name=…&type=…` sends the JSON in the body as a message.

`/api/send` only sends on the channels in `--sendable-channels`. It also refuses requests from other websites' pages, by checking the `Origin` header.

Some channels can't be read. Messages over 256 KiB, like images, are too big for JSON. Channels that are read by pinning have a limited number of readers, and applications need those.

AOS can't make fetchers once the event loop is running. So the server makes one for every channel that can be read when it starts.

#### MCP

An assistant connects to `https://<robot>/mcp`. Run `trust_orin.py` first, so that it trusts the robot's certificate. Then, for Claude Code:

```
claude mcp add --transport http orin-1868-1 https://orin-1868-1.local/mcp
```

There are three tools:

- `list_channels` lists the channels.
- `get_latest` returns a channel's latest message.
- `wait_for` waits until a condition is true for a channel's messages.

Conditions are written in a subset of CEL, which AI models already know. For example, `abs(wrap(heading - goal)) > radians(5)`, `changed(state)` or `stale(1s)`. The server checks a condition against the channel's schema before it waits, so a misspelled field is reported right away. If the wait times out, the reply has the range of each field, to show how close it got.

Waits check for new messages every 100 ms. A channel keeps its messages for 2 seconds by default, so none are missed. Up to 16 waits can run at once, for up to 5 minutes each.

`rmcp`, the official Rust library, implements the protocol. MCP is still changing, and the library keeps up with it. We only write the tools. Like `/api/send`, `/mcp` refuses requests from other websites' pages.

#### Logs

Under `/logs`: list logs with sizes, times, disk usage and the matches in them; download as stored (a file at a time with Range, or a whole log as a tar), or as MCAP through `log_to_mcap`; delete; later, MCP tools that query a log in simulation. Downloads are rate-limited so they can't stall the logger. See `frc/logs/README.md` for the routes.

- **Reading inside a log is C++**, `frc/logs:log_manager`, run as a child process: AOS stops the process on a corrupt log, which mustn't be robot_server, and a child can be stopped. It finds the matches (JoystickState), summarizes faults and text errors, and converts to MCAP. It runs at the lowest CPU and idle I/O priority.
- **Converting on the robot only runs while it's disabled**, read from JoystickState through the same fetchers as `/api`, and stops if the robot is enabled. It also stops short of the free space image_logger needs, so it can't stop logging.
- **Whether the robot got every log** is two folders beside the logs, `expected/` and `finished/`, with matching file names. image_logger writes them as logs start and close; robot_server adds an expected log when the robot is enabled with nothing logging, which the logger can't report if it isn't running. Plain files, so they can be compared without the page, and survive losing power.
- **Changing the logs** (converting, downloading to a laptop, deleting) takes the same `Origin` check as `/api`, and `logs_server` answers only to loopback names.
- **People's comments on logs are in both copies.** Each comment has an ID and a version, and merging keeps the latest of each, so the robot and any number of laptops can change them while apart. There are no accounts: names are whatever people type.
- **Copying elsewhere is a laptop's job.** `logs_server` is the same routes on a laptop, over the logs it has downloaded, with two more: the robot's list, and downloading one the user picked. It converts each as it arrives, so logs can be looked at in Foxglove with the robot off. Laptops download over HTTPS, trusting the team CA.
- **One page** serves both, asking `/logs/info` which it's on. It opens MCAPs in the Foxglove desktop app (`foxglove://open`), which reads them with Range requests, so `/logs/mcap` answers CORS.

#### Foxglove

`wss://<robot>/foxglove` is proxied to the Foxglove server on the robot. That server doesn't have to change, and Foxglove gets the robot's certificate. Proxying copies each message one more time. That is cheap, because we don't send images to Foxglove.

### Not built yet

- **More MCP tools for reading**, like the configuration, timing reports, and which applications are running.
- **MCP tools that change the robot**, like sending messages and restarting applications. These will be off unless the robot's configuration turns them on, and will only send on the channels it lists.
- **MCP tools over logs**, to query one in simulation.
- **`wss://` in `frc/image_streamer`'s pages.**
- **`web_proxy`'s WebRTC in Rust.** This isn't planned for now.

## Consequences

Positive:

- Students can open the robot's pages and Foxglove over https, after trusting the CA once on each laptop.
- It works without internet.
- Someone who takes the CA's key can impersonate the team's robots, and nothing else.
- Renaming or reflashing a robot doesn't change anything on the laptops.
- A new feature doesn't need its own port or certificate.

Trade-offs:

- Someone has to run `install_team_ca.sh` after every flash.
- The CA's teams can't be changed. Adding a team takes a new CA, which every laptop has to trust.
- We depend on browsers and operating systems to enforce name constraints. RFC 5280 doesn't require that for a CA that the user installed. We believe that current ones do, but haven't tested all of them. See Verification.
- There is no login. Anyone on the robot's network can send on the channels that the configuration lists.

## Alternatives considered

Certificates:

- **A public certificate, like from Let's Encrypt.** Let's Encrypt can't issue one for a `.local` name, and neither can any other public CA. We would have to give each robot a public name, and then add it to every laptop's hosts file so that it works without internet.
- **A normal private CA.** This is the simplest. But anyone with its key can impersonate any site to our laptops, so the key can't be on robots.
- **Only a CA for each robot.** There is no key to copy. But laptops have to trust every robot, and again after each rename or reflash. This is still what a robot does without the team CA.
- **Publishing the team CA's key.** Nobody has to copy it to robots. But then anyone could impersonate our robots, on any network that a student's laptop is on.
- **A self-signed certificate for each robot.** This doesn't depend on name constraints. But macOS limits these to 825 days, so laptops would have to trust them again every two years.

The server:

- **stunnel in front of the servers we have.** This takes no code, but doesn't help with MCP or logs.
- **TLS in seasocks**, which `web_proxy` uses. It doesn't support TLS, and we would still have to build MCP and logs.
- **C++.** See "Why Rust".
- **Separate threads for AOS and tokio.** See ADR 0008.
- **Implementing MCP ourselves.** We did this first. It didn't take much code, but it only supported older versions of the protocol, and we would have had to keep updating it.
- **Moving `web_proxy`'s WebRTC to Rust now.** Rust has libraries for this. But `web_proxy` works, and has its own way of splitting up messages, which our pages depend on. Moving it is a project of its own, and nothing here needs it.
- **Converting flatbuffers to JSON in Rust.** Rust doesn't have a library that does this from a schema.
- **Sending everything through `web_proxy`'s data channels.** One 60 Hz channel uses about 0.5 Mbit/s for each camera. That is too much for a page that only shows a count. Pages use `/api/latest` a few times a second instead.
- **aws-lc-rs for cryptography**, which is what rustls uses by default. It needs cmake and a large C build, so we use ring.

## Verification

With OpenSSL 3.5:

- A team CA for teams 1868, 9968 and 123 works for `orin-1868-5.local`, `orin-123-0.local`, `10.18.68.5` and `10.1.23.200`. It is rejected for `google.com`, `orin-1234-1.local`, `orin.local`, `10.18.69.1`, `192.168.0.1` and `::1`.
- A robot's own CA only works for that robot's name and address.
- Certificates for email, code signing and TLS clients are rejected, and so is anything signed by another CA under this one.
- Renaming a robot to another name that the team CA covers issues a new server certificate. Renaming it to one that isn't covered fails, and changes nothing.
- `trust_orin.py` accepts both kinds of CA, and refuses ones with other limits.

On orin-1868-1, with Chrome on Linux:

- The pages, Foxglove, and WebRTC through `/ws` all work over https.
- Port 80 sends a laptop that trusts the robot to https, and explains what to do on one that doesn't.
- `/api/latest` returns messages as JSON, and refuses image channels.
- The server runs as `pi`, and doesn't keep any of root's privileges.

Still to do, before students depend on this:

- Sign a certificate for `google.com` with the team CA. Check that Chrome, Safari, Edge and Firefox reject it on macOS and Windows.
- Run `trust_orin.py` on macOS and Windows.

## References

- RFC 5280, section 4.2.1.10, for name constraints.
- ADR 0008, for how tokio runs on the event loop's thread.
- In meta-tvs: `make_team_ca.sh`, `install_team_ca.sh`, `trust_orin.py`, `aos_make_tls_cert`, `aos-tls.service` and `docs/details.md`.
