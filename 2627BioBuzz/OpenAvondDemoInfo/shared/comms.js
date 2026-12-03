/**
 * Shared Communication & Safety Module
 * OpenAvond Demo - JTeCh Masters FTC Team 32722
 *
 * Handles WebSocket communication, safety validation, and command protocols
 * for both Guest and Admin interfaces.
 */

// ============================================
// CONFIGURATION
// ============================================
const CONFIG = {
  // WebSocket - can be overridden via URL param ?ws=ws://...
  DEFAULT_WS_URL: 'ws://192.168.43.1:8765',
  RECONNECT_DELAY: 3000,
  HEARTBEAT_INTERVAL: 5000,

  // Safety limits
  SAFETY: {
    MAX_SPEED: 0.8,           // m/s - reduced for guest use
    MAX_ANGULAR_SPEED: 1.5,   // rad/s
    MAX_FLYWHEEL_RPM: 4500,
    MIN_BATTERY_VOLTAGE: 11.0,
    MAX_MOTOR_CURRENT: 15,    // Amps
    EMERGENCY_STOP_TIMEOUT: 100, // ms
    ALLOWED_GUEST_ACTIONS: [
      'drive',
      'look',
      'intake',
      'stop'
    ],
    RESTRICTED_ACTIONS: [
      'shoot',
      'aim',
      'push',
      'flywheel_spinup',
      'emergency_override'
    ]
  },

  // Field dimensions (meters)
  FIELD: {
    WIDTH: 3.66,
    HEIGHT: 3.66,
    TILE_SIZE: 0.61,
    ORIGIN_OFFSET: { x: 0, y: 0 } // Center of field
  },

  // Match timing (seconds)
  MATCH: {
    AUTO: 30,
    TRANSITION: 8,
    TELEOP: 120,
    TOTAL: 158
  }
};

// ============================================
// MESSAGE TYPES & PROTOCOL
// ============================================
const MSG_TYPE = {
  // Robot -> UI
  STATE: 'state',
  TELEMETRY: 'telemetry',
  ERROR: 'error',
  EVENT: 'event',
  ACK: 'ack',

  // UI -> Robot
  COMMAND: 'cmd',
  PERMISSION_REQUEST: 'perm_req',
  PERMISSION_GRANT: 'perm_grant',
  PERMISSION_DENY: 'perm_deny',
  SAFETY_OVERRIDE: 'safety_override',
  EMERGENCY_STOP: 'emergency_stop',

  // Admin <-> Guest sync
  GUEST_PERMISSIONS: 'guest_perms',
  GUEST_ACTION: 'guest_action',
  ADMIN_OVERRIDE: 'admin_override'
};

const ROBOT_CMD = {
  DRIVE: 'drive',
  LOOK: 'look',
  INTAKE: 'intake',
  SHOOT: 'shoot',
  AIM: 'aim',
  PUSH: 'push',
  FLYWHEEL: 'flywheel',
  STOP: 'stop',
  EMERGENCY_STOP: 'estop',
  START: 'start',
  RESET: 'reset'
};

const ROBOT_STATUS = {
  WAIT: 'WAIT',
  ACTIVE: 'ACTIVE',
  ERROR: 'ERROR',
  ESTOP: 'EMERGENCY_STOP'
};

const ROBOT_PART = {
  OVERVIEW: 'overview',
  DRIVE: 'drive',
  INTAKE: 'intake',
  LAUNCHER: 'launcher',
  AIMER: 'aimer',
  PUSHER: 'pusher'
};

// ============================================
// SAFETY VALIDATOR
// ============================================
class SafetyValidator {
  constructor(config = CONFIG.SAFETY) {
    this.config = config;
    this.lastEmergencyStop = 0;
    this.violationCount = 0;
    this.maxViolations = 3;
  }

  /**
   * Validate a drive command for safety
   */
  validateDrive(cmd, robotState) {
    const errors = [];
    const warnings = [];

    // Check speed limits
    const speed = Math.hypot(cmd.vx || 0, cmd.vy || 0);
    if (speed > this.config.MAX_SPEED) {
      errors.push(`Speed ${speed.toFixed(2)} m/s exceeds max ${this.config.MAX_SPEED} m/s`);
    }

    const angularSpeed = Math.abs(cmd.omega || 0);
    if (angularSpeed > this.config.MAX_ANGULAR_SPEED) {
      errors.push(`Angular speed ${angularSpeed.toFixed(2)} rad/s exceeds max ${this.config.MAX_ANGULAR_SPEED} rad/s`);
    }

    // Check battery
    if (robotState?.battery !== undefined && robotState.battery < this.config.MIN_BATTERY_VOLTAGE) {
      errors.push(`Battery too low: ${robotState.battery}V (min ${this.config.MIN_BATTERY_VOLTAGE}V)`);
    }

    // Check motor currents
    if (robotState?.motors) {
      for (const motor of robotState.motors) {
        if (motor.amps > this.config.MAX_MOTOR_CURRENT) {
          warnings.push(`Motor ${motor.name} current high: ${motor.amps}A`);
        }
      }
    }

    // Check robot status
    if (robotState?.status === ROBOT_STATUS.ERROR || robotState?.status === ROBOT_STATUS.ESTOP) {
      errors.push(`Robot in ${robotState.status} state`);
    }

    // Check if in match and not in teleop
    if (robotState?.match) {
      const elapsed = robotState.match.elapsed || 0;
      if (elapsed < CONFIG.MATCH.AUTO) {
        warnings.push('Robot in autonomous period - drive commands may be ignored');
      }
    }

    return {
      safe: errors.length === 0,
      errors,
      warnings,
      clamped: this.clampDrive(cmd)
    };
  }

  /**
   * Clamp drive values to safety limits
   */
  clampDrive(cmd) {
    const vx = Math.max(-this.config.MAX_SPEED, Math.min(this.config.MAX_SPEED, cmd.vx || 0));
    const vy = Math.max(-this.config.MAX_SPEED, Math.min(this.config.MAX_SPEED, cmd.vy || 0));
    const omega = Math.max(-this.config.MAX_ANGULAR_SPEED, Math.min(this.config.MAX_ANGULAR_SPEED, cmd.omega || 0));

    // Also clamp combined vector magnitude
    const mag = Math.hypot(vx, vy);
    if (mag > this.config.MAX_SPEED) {
      const scale = this.config.MAX_SPEED / mag;
      return { vx: vx * scale, vy: vy * scale, omega };
    }

    return { vx, vy, omega };
  }

  /**
   * Validate shooter/flywheel commands
   */
  validateShooter(cmd, robotState) {
    const errors = [];
    const warnings = [];

    if (cmd.targetRpm !== undefined) {
      if (cmd.targetRpm > this.config.MAX_FLYWHEEL_RPM) {
        errors.push(`Flywheel RPM ${cmd.targetRpm} exceeds max ${this.config.MAX_FLYWHEEL_RPM}`);
      }
      if (cmd.targetRpm < 0) {
        errors.push('Flywheel RPM cannot be negative');
      }
    }

    if (robotState?.battery !== undefined && robotState.battery < this.config.MIN_BATTERY_VOLTAGE + 1) {
      warnings.push(`Battery low for shooting: ${robotState.battery}V`);
    }

    if (robotState?.stats?.flywheelRpm !== undefined && robotState.stats.flywheelRpm > this.config.MAX_FLYWHEEL_RPM * 1.1) {
      errors.push(`Flywheel overspeed: ${robotState.stats.flywheelRpm} RPM`);
    }

    return { safe: errors.length === 0, errors, warnings };
  }

  /**
   * Validate aim command
   */
  validateAim(cmd, robotState) {
    const errors = [];
    const warnings = [];

    if (cmd.angle !== undefined) {
      // Aim angle limits (degrees) - typical range for FTC
      const MIN_AIM = -10;
      const MAX_AIM = 60;
      if (cmd.angle < MIN_AIM || cmd.angle > MAX_AIM) {
        errors.push(`Aim angle ${cmd.angle}° outside safe range [${MIN_AIM}, ${MAX_AIM}]`);
      }
    }

    return { safe: errors.length === 0, errors, warnings };
  }

  /**
   * Check if action requires admin confirmation
   */
  requiresAdminConfirmation(action) {
    return this.config.RESTRICTED_ACTIONS.includes(action);
  }

  /**
   * Check if guest is allowed to perform action
   */
  isGuestAllowed(action, guestPermissions = {}) {
    if (!guestPermissions.enabled) return false;
    if (guestPermissions.allowedActions && !guestPermissions.allowedActions.includes(action)) return false;
    if (guestPermissions.blockedActions && guestPermissions.blockedActions.includes(action)) return false;
    return this.config.ALLOWED_GUEST_ACTIONS.includes(action);
  }

  /**
   * Record safety violation
   */
  recordViolation() {
    this.violationCount++;
    if (this.violationCount >= this.maxViolations) {
      this.triggerEmergencyStop();
    }
  }

  /**
   * Trigger emergency stop
   */
  triggerEmergencyStop() {
    const now = Date.now();
    if (now - this.lastEmergencyStop < this.config.EMERGENCY_STOP_TIMEOUT) return;
    this.lastEmergencyStop = now;
    return { type: MSG_TYPE.EMERGENCY_STOP, timestamp: now, reason: 'Safety violation threshold exceeded' };
  }

  resetViolations() {
    this.violationCount = 0;
  }
}

// ============================================
// WEBSOCKET MANAGER
// ============================================
class WebSocketManager {
  constructor(url = null, options = {}) {
    this.url = url || new URLSearchParams(location.search).get('ws') || CONFIG.DEFAULT_WS_URL;
    this.ws = null;
    this.listeners = new Map();
    this.reconnectAttempts = 0;
    this.maxReconnectAttempts = options.maxReconnectAttempts || 10;
    this.heartbeatTimer = null;
    this.isConnected = false;
    this.messageQueue = [];
    this.lastMessageTime = 0;
    this.robotState = null;

    this.onOpen = options.onOpen || (() => {});
    this.onClose = options.onClose || (() => {});
    this.onError = options.onError || (() => {});
    this.onMessage = options.onMessage || (() => {});
  }

  connect() {
    if (this.ws?.readyState === WebSocket.OPEN) return Promise.resolve();

    return new Promise((resolve, reject) => {
      try {
        this.ws = new WebSocket(this.url);

        this.ws.onopen = () => {
          this.isConnected = true;
          this.reconnectAttempts = 0;
          this.startHeartbeat();
          this.flushQueue();
          this.onOpen();
          resolve();
        };

        this.ws.onmessage = (event) => {
          this.lastMessageTime = Date.now();
          try {
            const msg = JSON.parse(event.data);
            this.handleMessage(msg);
          } catch (e) {
            console.warn('Failed to parse message:', e);
          }
        };

        this.ws.onclose = () => {
          this.isConnected = false;
          this.stopHeartbeat();
          this.onClose();
          this.scheduleReconnect();
        };

        this.ws.onerror = (error) => {
          this.onError(error);
          if (!this.isConnected) reject(error);
        };

        // Connection timeout
        setTimeout(() => {
          if (!this.isConnected) {
            this.ws?.close();
            reject(new Error('Connection timeout'));
          }
        }, 5000);

      } catch (e) {
        reject(e);
      }
    });
  }

  handleMessage(msg) {
    // Update robot state cache
    if (msg.type === MSG_TYPE.STATE || msg.type === MSG_TYPE.TELEMETRY) {
      this.robotState = { ...this.robotState, ...msg.payload };
    }

    // Notify listeners
    const typeListeners = this.listeners.get(msg.type) || [];
    const allListeners = this.listeners.get('*') || [];
    [...typeListeners, ...allListeners].forEach(cb => cb(msg));

    this.onMessage(msg);
  }

  send(type, payload = {}) {
    const msg = { type, payload, timestamp: Date.now() };

    if (this.ws?.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(msg));
      return Promise.resolve();
    } else {
      // Queue for later
      this.messageQueue.push(msg);
      return this.connect().then(() => this.flushQueue());
    }
  }

  flushQueue() {
    while (this.messageQueue.length > 0 && this.ws?.readyState === WebSocket.OPEN) {
      const msg = this.messageQueue.shift();
      this.ws.send(JSON.stringify(msg));
    }
  }

  startHeartbeat() {
    this.stopHeartbeat();
    this.heartbeatTimer = setInterval(() => {
      if (this.ws?.readyState === WebSocket.OPEN) {
        this.send('ping', {});
      }
    }, CONFIG.HEARTBEAT_INTERVAL);
  }

  stopHeartbeat() {
    if (this.heartbeatTimer) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }

  scheduleReconnect() {
    if (this.reconnectAttempts >= this.maxReconnectAttempts) {
      console.error('Max reconnection attempts reached');
      return;
    }

    const delay = Math.min(CONFIG.RECONNECT_DELAY * Math.pow(1.5, this.reconnectAttempts), 30000);
    this.reconnectAttempts++;

    setTimeout(() => this.connect(), delay);
  }

  on(type, callback) {
    if (!this.listeners.has(type)) this.listeners.set(type, []);
    this.listeners.get(type).push(callback);
    return () => this.off(type, callback);
  }

  off(type, callback) {
    const list = this.listeners.get(type);
    if (list) {
      const idx = list.indexOf(callback);
      if (idx >= 0) list.splice(idx, 1);
    }
  }

  disconnect() {
    this.stopHeartbeat();
    this.ws?.close();
    this.ws = null;
    this.isConnected = false;
  }

  getRobotState() {
    return this.robotState;
  }
}

// ============================================
// COMMAND BUILDER
// ============================================
class CommandBuilder {
  static drive(vx, vy, omega = 0) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.DRIVE,
        vx: Number(vx.toFixed(3)),
        vy: Number(vy.toFixed(3)),
        omega: Number(omega.toFixed(3))
      }
    };
  }

  static look(targetX, targetY) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.LOOK,
        x: Number(targetX.toFixed(3)),
        y: Number(targetY.toFixed(3))
      }
    };
  }

  static intake(power = 1.0) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.INTAKE,
        power: Number(Math.max(-1, Math.min(1, power)).toFixed(2))
      }
    };
  }

  static shoot(confirm = false) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.SHOOT,
        confirm
      }
    };
  }

  static aim(angle) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.AIM,
        angle: Number(angle.toFixed(1))
      }
    };
  }

  static push(position) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.PUSH,
        position: Number(Math.max(0, Math.min(1, position)).toFixed(2))
      }
    };
  }

  static flywheel(rpm) {
    return {
      type: MSG_TYPE.COMMAND,
      payload: {
        cmd: ROBOT_CMD.FLYWHEEL,
        rpm: Math.max(0, Math.min(CONFIG.SAFETY.MAX_FLYWHEEL_RPM, Math.round(rpm)))
      }
    };
  }

  static stop() {
    return {
      type: MSG_TYPE.COMMAND,
      payload: { cmd: ROBOT_CMD.STOP }
    };
  }

  static emergencyStop() {
    return {
      type: MSG_TYPE.EMERGENCY_STOP,
      payload: { cmd: ROBOT_CMD.EMERGENCY_STOP, timestamp: Date.now() }
    };
  }

  static start() {
    return {
      type: MSG_TYPE.COMMAND,
      payload: { cmd: ROBOT_CMD.START }
    };
  }

  static permissionRequest(action, params = {}) {
    return {
      type: MSG_TYPE.PERMISSION_REQUEST,
      payload: { action, params, timestamp: Date.now() }
    };
  }

  static permissionGrant(requestId, granted = true) {
    return {
      type: granted ? MSG_TYPE.PERMISSION_GRANT : MSG_TYPE.PERMISSION_DENY,
      payload: { requestId, granted, timestamp: Date.now() }
    };
  }
}

// ============================================
// GUEST PERMISSIONS MANAGER
// ============================================
class GuestPermissionsManager {
  constructor() {
    this.permissions = {
      enabled: false,
      allowedActions: [...CONFIG.SAFETY.ALLOWED_GUEST_ACTIONS],
      blockedActions: [...CONFIG.SAFETY.RESTRICTED_ACTIONS],
      maxSpeed: CONFIG.SAFETY.MAX_SPEED * 0.5, // 50% for guests
      maxFlywheelRpm: 3000,
      requireConfirmation: [...CONFIG.SAFETY.RESTRICTED_ACTIONS],
      sessionTimeout: 5 * 60 * 1000, // 5 minutes
      lastActivity: Date.now()
    };
    this.listeners = [];
  }

  setPermissions(perms) {
    this.permissions = { ...this.permissions, ...perms };
    this.notifyListeners();
  }

  getPermissions() {
    return { ...this.permissions };
  }

  canPerform(action) {
    if (!this.permissions.enabled) return false;
    if (this.permissions.blockedActions.includes(action)) return false;
    return this.permissions.allowedActions.includes(action);
  }

  needsConfirmation(action) {
    return this.permissions.requireConfirmation.includes(action);
  }

  getMaxSpeed() {
    return this.permissions.maxSpeed;
  }

  getMaxFlywheelRpm() {
    return this.permissions.maxFlywheelRpm;
  }

  updateActivity() {
    this.permissions.lastActivity = Date.now();
  }

  isSessionExpired() {
    return Date.now() - this.permissions.lastActivity > this.permissions.sessionTimeout;
  }

  onChange(callback) {
    this.listeners.push(callback);
    return () => {
      const idx = this.listeners.indexOf(callback);
      if (idx >= 0) this.listeners.splice(idx, 1);
    };
  }

  notifyListeners() {
    this.listeners.forEach(cb => cb(this.getPermissions()));
  }

  // Presets for different guest types
  static PRESETS = {
    KIDS: {
      enabled: true,
      allowedActions: ['drive', 'look', 'stop'],
      blockedActions: ['intake', 'shoot', 'aim', 'push', 'flywheel_spinup'],
      maxSpeed: 0.3,
      maxFlywheelRpm: 0,
      requireConfirmation: ['intake']
    },
    BEGINNER: {
      enabled: true,
      allowedActions: ['drive', 'look', 'intake', 'stop'],
      blockedActions: ['shoot', 'aim', 'push', 'flywheel_spinup'],
      maxSpeed: 0.5,
      maxFlywheelRpm: 0,
      requireConfirmation: []
    },
    EXPERIENCED: {
      enabled: true,
      allowedActions: ['drive', 'look', 'intake', 'stop'],
      blockedActions: ['shoot', 'aim', 'push'],
      maxSpeed: 0.7,
      maxFlywheelRpm: 3500,
      requireConfirmation: ['flywheel_spinup']
    },
    DEMO: {
      enabled: true,
      allowedActions: ['drive', 'look', 'intake', 'stop'],
      blockedActions: [],
      maxSpeed: 0.8,
      maxFlywheelRpm: 4500,
      requireConfirmation: ['shoot', 'aim', 'push', 'flywheel_spinup']
    }
  };
}

// ============================================
// EXPORTS
// ============================================
if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    CONFIG,
    MSG_TYPE,
    ROBOT_CMD,
    ROBOT_STATUS,
    ROBOT_PART,
    SafetyValidator,
    WebSocketManager,
    CommandBuilder,
    GuestPermissionsManager
  };
} else {
  // Browser globals
  window.OpenAvond = window.OpenAvond || {};
  Object.assign(window.OpenAvond, {
    CONFIG,
    MSG_TYPE,
    ROBOT_CMD,
    ROBOT_STATUS,
    ROBOT_PART,
    SafetyValidator,
    WebSocketManager,
    CommandBuilder,
    GuestPermissionsManager
  });
}