/**
 * Common Hardware Transport Interface Contract.
 * Implemented independently by:
 *   1. Web Serial Transport (HardwareSerialClient)
 *   2. MQTT Wireless Transport (MqttWirelessTransport)
 *   3. Mock Transports (HardwareSerialClient mock mode / MockMqttTransport)
 *
 * Every adapter exposes a consistent lifecycle and messaging surface:
 *   - connect(options)
 *   - disconnect()
 *   - sendCommand(cmd, args)
 *   - subscribe(topic, options)
 *   - publish(topic, payload, options)
 *   - connectionState()
 *   - onMessage(handler)
 *   - onError(handler)
 */

export const TRANSPORT_MODES = Object.freeze({
  OFFLINE: 'offline',
  WEB_SERIAL: 'webserial',
  MQTT_WIRELESS: 'mqtt',
  MOCK_SERIAL: 'mock',
  MOCK_MQTT: 'mqtt_mock'
});

export const REQUIRED_TRANSPORT_METHODS = Object.freeze([
  'connect',
  'disconnect',
  'sendCommand',
  'subscribe',
  'publish',
  'connectionState',
  'onMessage',
  'onError'
]);

export function assertTransportContract(adapter, name = 'TransportAdapter') {
  for (const method of REQUIRED_TRANSPORT_METHODS) {
    if (typeof adapter?.[method] !== 'function') {
      throw new Error(`${name} is missing required transport method: ${method}()`);
    }
  }
  return true;
}

export class BaseTransportAdapter {
  constructor() {
    this._messageHandlers = new Set();
    this._errorHandlers = new Set();
  }

  onMessage(handler) {
    if (typeof handler === 'function') this._messageHandlers.add(handler);
    return () => this._messageHandlers.delete(handler);
  }

  onError(handler) {
    if (typeof handler === 'function') this._errorHandlers.add(handler);
    return () => this._errorHandlers.delete(handler);
  }

  _emitMessage(msg) {
    for (const fn of this._messageHandlers) {
      try { fn(msg); } catch { /* isolate listener errors */ }
    }
  }

  _emitError(err) {
    for (const fn of this._errorHandlers) {
      try { fn(err); } catch { /* isolate listener errors */ }
    }
  }

  async connect() {
    throw new Error('connect() must be implemented by transport subclass');
  }

  async disconnect() {
    throw new Error('disconnect() must be implemented by transport subclass');
  }

  async sendCommand() {
    throw new Error('sendCommand() must be implemented by transport subclass');
  }

  async subscribe() {
    return { ok: false, error: 'subscribe() not supported by this transport.' };
  }

  async publish() {
    return { ok: false, error: 'publish() not supported by this transport.' };
  }

  connectionState() {
    return { connected: false, mode: TRANSPORT_MODES.OFFLINE };
  }
}
