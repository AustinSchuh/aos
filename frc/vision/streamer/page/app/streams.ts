import {Injectable, NgZone, OnDestroy} from '@angular/core';

import {
  cameraForTransceiver,
  FromStreamer,
  parseFromStreamer,
  rejectsEveryTrack,
  StreamQuality,
  ToStreamer,
} from '../lib/signalling.js';
import {
  FrameWatch,
  InboundSample,
  RateWindow,
  StreamRates,
} from '../lib/rates.js';

/** One camera's video, and what we know about it. */
export interface CameraVideo {
  /** Null until its track arrives. */
  stream: MediaStream | null;
  rates: StreamRates | null;
  /** The size of the video being sent, in pixels.  Null until it's known. */
  width: number | null;
  height: number | null;
  /** How long it has been since the last new frame, in ms.  0 while frames are arriving. */
  stoppedMs: number;
}

/**
 * The cameras' video from camera_streamer.  One WebRTC peer connection carries every camera.  It
 * is set up over a WebSocket at wss://<robot>/cameras/ws.
 *
 * The page asks for the cameras in its view, which is every camera unless a tab picks some.  It
 * asks for none unless `watching`, so that a hidden page doesn't cost the robot anything.
 *
 * Changes made after an `await` have to be wrapped in zone.run().  Angular only redraws for
 * changes made inside its zone, which zone.js keeps track of.  The bundle uses native async
 * functions, and zone.js can't see when those continue.  Without zone.run(), a change would only
 * show at the next unrelated event.
 */
@Injectable({providedIn: 'root'})
export class CameraStreams implements OnDestroy {
  /** The numbers of the cameras camera_streamer has. */
  cameras: number[] = [];
  /**
   * The connection's state, such as 'connecting', 'connected' or 'disconnected', or what went
   * wrong.
   */
  status = 'connecting';
  /** Each camera's video, by camera number. */
  readonly video = new Map<number, CameraVideo>();

  private socket: WebSocket | null = null;
  private pc: RTCPeerConnection | null = null;
  /** The cameras in the current offer, in the order of its m-lines. */
  private offerCameras: number[] = [];
  private watching = true;
  /** The cameras to watch, or null for all of them, and the quality to stream them at. */
  private view: {cameras: number[] | null; quality: StreamQuality} = {
    cameras: null,
    quality: 'grid',
  };
  /** Each camera's recent stats samples, to compute its rates and to notice when frames stop. */
  private readonly windows = new Map<number, RateWindow>();
  private readonly watches = new Map<number, FrameWatch>();
  private readonly statsTimer: ReturnType<typeof setInterval>;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private destroyed = false;
  /**
   * A chain of promises which handles the signalling messages one at a time, in order.
   *
   * camera_streamer sends its ICE candidates right after its offer.  Setting the offer is
   * asynchronous, and the browser refuses a candidate which is added before that finishes.  Chrome
   * hides its own candidates behind mDNS names which the robot can't resolve.  So if the robot's
   * candidates are lost, neither side can reach the other, and the connection stays at
   * 'connecting'.
   */
  private messages: Promise<void> = Promise.resolve();

  constructor(private readonly zone: NgZone) {
    this.connect();
    this.statsTimer = setInterval(() => void this.sampleStats(), 400);
  }

  ngOnDestroy(): void {
    this.destroyed = true;
    clearInterval(this.statsTimer);
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
    }
    this.closeSession();
    this.socket?.close();
  }

  /** Sets whether camera_streamer should send any video. */
  setWatching(watching: boolean): void {
    if (watching === this.watching) {
      return;
    }
    this.watching = watching;
    if (!watching) {
      this.closeSession();
    }
    this.sendWatch();
  }

  /**
   * Sets which cameras camera_streamer should send, or null for every camera, and at what
   * quality.  A new view starts a new WebRTC session.
   */
  setView(cameras: number[] | null, quality: StreamQuality): void {
    if (JSON.stringify({cameras, quality}) === JSON.stringify(this.view)) {
      return;
    }
    this.view = {cameras, quality};
    this.sendWatch();
  }

  /** Returns `camera`'s video, and adds an empty one if there isn't one yet. */
  videoFor(camera: number): CameraVideo {
    let video = this.video.get(camera);
    if (!video) {
      video = {
        stream: null,
        rates: null,
        width: null,
        height: null,
        stoppedMs: 0,
      };
      this.video.set(camera, video);
    }
    return video;
  }

  private send(message: ToStreamer): void {
    if (this.socket?.readyState === WebSocket.OPEN) {
      this.socket.send(JSON.stringify(message));
    }
  }

  /** Tells camera_streamer which cameras to send, and at what quality. */
  private sendWatch(): void {
    const cameras = (this.view.cameras ?? this.cameras).filter((camera) =>
      this.cameras.includes(camera),
    );
    this.send({
      type: 'watch',
      cameras: this.watching ? cameras : [],
      quality: this.view.quality,
    });
  }

  /** Opens the signalling WebSocket, and opens it again 2 seconds after it closes. */
  private connect(): void {
    this.status = 'connecting';
    const socket = new WebSocket(`wss://${location.host}/cameras/ws`);
    this.socket = socket;
    socket.onmessage = (event) => {
      const message = parseFromStreamer(String(event.data));
      if (message) {
        this.messages = this.messages
          .then(() => this.onMessage(message))
          .catch((error) => console.warn('camera_streamer message:', error));
      }
    };
    socket.onclose = () => {
      this.status = 'disconnected';
      this.closeSession();
      if (!this.destroyed) {
        this.reconnectTimer = setTimeout(() => this.connect(), 2000);
      }
    };
  }

  private async onMessage(message: FromStreamer): Promise<void> {
    switch (message.type) {
      case 'cameras':
        this.cameras = message.cameras;
        for (const camera of this.cameras) {
          this.videoFor(camera);
        }
        this.sendWatch();
        break;
      case 'offer':
        try {
          await this.onOffer(message.sdp, message.cameras);
        } catch (error) {
          this.zone.run(() => (this.status = `failed: ${String(error)}`));
        }
        break;
      case 'ice':
        try {
          await this.pc?.addIceCandidate({
            candidate: message.candidate,
            sdpMLineIndex: message.sdpMLineIndex,
          });
        } catch (error) {
          console.warn('ICE candidate refused:', error);
        }
        break;
      case 'error':
        console.warn('camera_streamer:', message.message);
        this.status = message.message;
        break;
    }
  }

  /** Closes the peer connection, and clears every camera's video. */
  private closeSession(): void {
    this.pc?.close();
    this.pc = null;
    this.offerCameras = [];
    this.windows.clear();
    this.watches.clear();
    for (const video of this.video.values()) {
      video.stream = null;
      video.rates = null;
      video.stoppedMs = 0;
    }
  }

  /**
   * Answers an offer from camera_streamer.  The offer has one m-line for each camera, in the same
   * order as `cameras`.
   */
  private async onOffer(sdp: string, cameras: number[]): Promise<void> {
    // A new offer replaces the old session.  camera_streamer sends one when a camera restarts or
    // changes size.
    this.closeSession();
    // Everything is on the robot's network, so STUN and TURN aren't needed.
    const pc = new RTCPeerConnection({iceServers: []});
    this.pc = pc;
    this.offerCameras = cameras;
    pc.ontrack = (event) => {
      const camera = cameraForTransceiver(
        cameras,
        pc.getTransceivers().indexOf(event.transceiver),
      );
      if (camera !== null) {
        this.zone.run(
          () => (this.videoFor(camera).stream = new MediaStream([event.track])),
        );
      }
    };
    pc.onicecandidate = (event) => {
      if (event.candidate?.candidate) {
        this.send({
          type: 'ice',
          candidate: event.candidate.candidate,
          sdpMLineIndex: event.candidate.sdpMLineIndex ?? 0,
        });
      }
    };
    pc.onconnectionstatechange = () => {
      this.zone.run(() => (this.status = pc.connectionState));
    };
    await pc.setRemoteDescription({type: 'offer', sdp});
    const answer = await pc.createAnswer();
    await pc.setLocalDescription(answer);
    const answerSdp = pc.localDescription?.sdp ?? answer.sdp ?? '';
    if (rejectsEveryTrack(answerSdp)) {
      // Say what is wrong.  Otherwise the status would stay at 'connecting' with no explanation.
      const profiles = sdp.match(/profile-level-id=[0-9a-f]+/gi) ?? [];
      console.warn(
        'This browser refused every camera track; offered',
        [...new Set(profiles)].join(', '),
      );
      this.zone.run(
        () => (this.status = "failed: this browser can't decode the video"),
      );
    }
    this.send({type: 'answer', sdp: answerSdp});
  }

  /**
   * Updates each camera's frame rate, bit rate and video size from the WebRTC stats.  One stats
   * report covers the whole connection, so every camera is updated together.
   */
  private async sampleStats(): Promise<void> {
    const pc = this.pc;
    if (!pc) {
      return;
    }
    // The stats identify a track by its m-line's mid, so map each mid to its camera.
    const cameraForMid = new Map<string, number>();
    pc.getTransceivers().forEach((transceiver, index) => {
      const camera = cameraForTransceiver(this.offerCameras, index);
      if (transceiver.mid !== null && camera !== null) {
        cameraForMid.set(transceiver.mid, camera);
      }
    });
    const report = await pc.getStats();
    const updates: [number, InboundSample, StreamRates | null, number][] = [];
    report.forEach((stats: Record<string, unknown>) => {
      if (stats['type'] !== 'inbound-rtp' || stats['kind'] !== 'video') {
        return;
      }
      const camera =
        typeof stats['mid'] === 'string'
          ? cameraForMid.get(stats['mid'])
          : undefined;
      if (camera === undefined) {
        return;
      }
      const number = (name: string) =>
        typeof stats[name] === 'number' ? (stats[name] as number) : null;
      const sample: InboundSample = {
        timestampMs: number('timestamp') ?? performance.now(),
        framesDecoded: number('framesDecoded') ?? 0,
        bytesReceived: number('bytesReceived') ?? 0,
        frameWidth: number('frameWidth'),
        frameHeight: number('frameHeight'),
      };
      let window = this.windows.get(camera);
      if (!window) {
        window = new RateWindow();
        this.windows.set(camera, window);
      }
      let watch = this.watches.get(camera);
      if (!watch) {
        watch = new FrameWatch();
        this.watches.set(camera, watch);
      }
      updates.push([
        camera,
        sample,
        window.add(sample),
        watch.add(sample.framesDecoded, sample.timestampMs),
      ]);
    });
    // A new session may have started while we waited for the stats.
    if (pc !== this.pc) {
      return;
    }
    this.zone.run(() => {
      for (const [camera, sample, rates, stoppedMs] of updates) {
        const video = this.videoFor(camera);
        video.rates = rates;
        video.stoppedMs = stoppedMs;
        video.width = sample.frameWidth;
        video.height = sample.frameHeight;
      }
    });
  }
}
