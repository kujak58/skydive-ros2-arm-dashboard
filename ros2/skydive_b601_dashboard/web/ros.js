// A small rosbridge v2 client: subscribe, publish, call services. Reconnects
// on its own and subscribes / advertises again after a reconnect.

export class Ros {
  constructor(url) {
    this.url = url;
    this.ws = null;
    this.connected = false;
    this.nextId = 1;
    this.subs = new Map(); // topic -> {type, options, callbacks:Set}
    this.ads = new Map(); // topic -> {type, latch}
    this.pending = new Map(); // id -> {resolve, reject, timer}
    this.listeners = { open: [], close: [] };
    this.closedByUs = false;
    this.connect();
  }

  on(event, callback) {
    this.listeners[event].push(callback);
  }

  connect() {
    let ws;
    try {
      ws = new WebSocket(this.url);
    } catch (err) {
      setTimeout(() => this.connect(), 1500);
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.connected = true;
      for (const [topic, s] of this.subs) this.sendSubscribe(topic, s);
      for (const [topic, a] of this.ads) this.send({ op: "advertise", topic, type: a.type, latch: a.latch });
      this.listeners.open.forEach((f) => f());
    };
    ws.onclose = () => {
      this.connected = false;
      for (const [id, p] of this.pending) {
        clearTimeout(p.timer);
        p.reject(new Error("connection lost"));
        this.pending.delete(id);
      }
      this.listeners.close.forEach((f) => f());
      if (!this.closedByUs) setTimeout(() => this.connect(), 1500);
    };
    ws.onerror = () => {}; // onclose follows
    ws.onmessage = (event) => this.receive(JSON.parse(event.data));
  }

  close() {
    this.closedByUs = true;
    if (this.ws) this.ws.close();
  }

  send(message) {
    if (this.connected) this.ws.send(JSON.stringify(message));
  }

  receive(m) {
    if (m.op === "publish") {
      const s = this.subs.get(m.topic);
      if (s) s.callbacks.forEach((f) => f(m.msg));
    } else if (m.op === "service_response") {
      const p = this.pending.get(m.id);
      if (!p) return;
      clearTimeout(p.timer);
      this.pending.delete(m.id);
      if (m.result === false) p.reject(new Error(typeof m.values === "string" ? m.values : "service failed"));
      else p.resolve(m.values || {});
    }
  }

  sendSubscribe(topic, s) {
    this.send({ op: "subscribe", id: `sub:${topic}`, topic, type: s.type, ...s.options });
  }

  // Returns a function that unsubscribes this callback.
  subscribe(topic, type, callback, options = {}) {
    let s = this.subs.get(topic);
    if (!s) {
      s = { type, options: { throttle_rate: 0, queue_length: 1, ...options }, callbacks: new Set() };
      this.subs.set(topic, s);
      this.sendSubscribe(topic, s);
    }
    s.callbacks.add(callback);
    return () => {
      s.callbacks.delete(callback);
      if (s.callbacks.size === 0) {
        this.subs.delete(topic);
        this.send({ op: "unsubscribe", id: `sub:${topic}`, topic });
      }
    };
  }

  advertise(topic, type, latch = false) {
    this.ads.set(topic, { type, latch });
    this.send({ op: "advertise", topic, type, latch });
  }

  publish(topic, msg) {
    this.send({ op: "publish", topic, msg });
  }

  call(service, args = {}, timeoutMs = 10000) {
    return new Promise((resolve, reject) => {
      if (!this.connected) {
        reject(new Error("not connected"));
        return;
      }
      const id = `call:${this.nextId++}`;
      const timer = setTimeout(() => {
        this.pending.delete(id);
        reject(new Error(`${service}: no answer`));
      }, timeoutMs);
      this.pending.set(id, { resolve, reject, timer });
      this.send({ op: "call_service", id, service, args });
    });
  }
}
