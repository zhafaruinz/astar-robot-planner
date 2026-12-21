import { generateProjectId } from './projectSchema.js';

/**
 * Browser-Local Project Persistence (Phase 5).
 * Uses IndexedDB in browser environments; falls back cleanly to an in-memory store
 * in Node.js unit tests or restricted contexts. No backend required.
 */

const DB_NAME = 'astar_robot_planner_db';
const DB_VERSION = 1;
const STORE_NAME = 'projects';

export function hasIndexedDB() {
  return typeof indexedDB !== 'undefined' && typeof indexedDB.open === 'function';
}

export class ProjectStorage {
  constructor(options = {}) {
    this.useMemory = Boolean(options.forceMemory) || !hasIndexedDB();
    this.memoryMap = new Map();
    this.dbPromise = null;
  }

  getBackendName() {
    return this.useMemory ? 'memory' : 'indexeddb';
  }

  #openDb() {
    if (this.dbPromise) return this.dbPromise;
    this.dbPromise = new Promise((resolve, reject) => {
      const req = indexedDB.open(DB_NAME, DB_VERSION);
      req.onupgradeneeded = () => {
        const db = req.result;
        if (!db.objectStoreNames.contains(STORE_NAME)) {
          db.createObjectStore(STORE_NAME, { keyPath: 'id' });
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => reject(req.error || new Error('Gagal membuka IndexedDB.'));
    });
    return this.dbPromise;
  }

  async listProjects() {
    if (this.useMemory) {
      return Array.from(this.memoryMap.values()).sort((a, b) =>
        (b.updatedAt || '').localeCompare(a.updatedAt || '')
      );
    }

    const db = await this.#openDb();
    return new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readonly');
      const req = tx.objectStore(STORE_NAME).getAll();
      req.onsuccess = () => {
        const list = (req.result || []).sort((a, b) =>
          (b.updatedAt || '').localeCompare(a.updatedAt || '')
        );
        resolve(list);
      };
      req.onerror = () => reject(req.error);
    });
  }

  async getProject(id) {
    if (this.useMemory) {
      const item = this.memoryMap.get(id);
      return item ? JSON.parse(JSON.stringify(item)) : null;
    }

    const db = await this.#openDb();
    return new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readonly');
      const req = tx.objectStore(STORE_NAME).get(id);
      req.onsuccess = () => resolve(req.result || null);
      req.onerror = () => reject(req.error);
    });
  }

  async saveProject(project) {
    const copy = JSON.parse(JSON.stringify({
      ...project,
      id: project.id || generateProjectId(),
      updatedAt: new Date().toISOString()
    }));

    if (this.useMemory) {
      this.memoryMap.set(copy.id, copy);
      return copy;
    }

    const db = await this.#openDb();
    return new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readwrite');
      tx.objectStore(STORE_NAME).put(copy);
      tx.oncomplete = () => resolve(copy);
      tx.onerror = () => reject(tx.error);
    });
  }

  async deleteProject(id) {
    if (this.useMemory) {
      this.memoryMap.delete(id);
      return true;
    }

    const db = await this.#openDb();
    return new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readwrite');
      tx.objectStore(STORE_NAME).delete(id);
      tx.oncomplete = () => resolve(true);
      tx.onerror = () => reject(tx.error);
    });
  }

  async duplicateProject(id, suffix = ' (Copy)') {
    const orig = await this.getProject(id);
    if (!orig) return null;
    const now = new Date().toISOString();
    const dup = {
      ...orig,
      id: generateProjectId(),
      name: `${orig.name}${suffix}`,
      createdAt: now,
      updatedAt: now
    };
    return this.saveProject(dup);
  }

  async renameProject(id, newName) {
    const orig = await this.getProject(id);
    if (!orig) return null;
    const clean = String(newName || '').trim();
    if (!clean) return orig;
    orig.name = clean;
    orig.updatedAt = new Date().toISOString();
    return this.saveProject(orig);
  }
}
