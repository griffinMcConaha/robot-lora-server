#!/usr/bin/env node
'use strict';

/**
 * release-gate.js
 *
 * Lightweight release checklist runner. It combines syntax checks, automated
 * tests, and optional live endpoint verification into one CI-friendly command.
 */

const { execSync } = require('node:child_process');

const BASE_URL = process.env.RELEASE_GATE_BASE_URL || process.env.BASE_URL || '';
const APP_API_KEY = process.env.RELEASE_GATE_APP_API_KEY || process.env.APP_API_KEY || '';

/** Run a shell command, streaming its output; throws if it fails, which fails the gate. */
function runCommand(commandLine) {
  try {
    execSync(commandLine, {
      stdio: 'inherit',
      env: process.env,
      windowsHide: true,
    });
  } catch {
    throw new Error(`${commandLine} failed`);
  }
}

/** fetch() a URL and parse JSON if possible; returns {response, body}. */
async function fetchJson(url, headers = {}) {
  const response = await fetch(url, { headers });
  let body = null;
  try {
    body = await response.json();
  } catch {
    body = null;
  }
  return { response, body };
}

/** Check a deployed server's /api/health and /api/metrics (sends the app key if set). */
async function runEndpointChecks() {
  // Reuse the same app-facing checks operators rely on after deploy.
  const headers = APP_API_KEY ? { 'x-api-key': APP_API_KEY } : {};

  const health = await fetchJson(`${BASE_URL}/api/health`, headers);
  if (health.response.status !== 200 || !health.body?.ok) {
    throw new Error(`/api/health check failed (status ${health.response.status})`);
  }

  const metrics = await fetchJson(`${BASE_URL}/api/metrics`, headers);
  if (metrics.response.status !== 200 || !metrics.body?.ok) {
    throw new Error(`/api/metrics check failed (status ${metrics.response.status}). Ensure an app API key is set.`);
  }

  const checks = health.body?.checks ?? {};
  if (!checks.db || !checks.bridge) {
    throw new Error(`/api/health reported failing checks: ${JSON.stringify(checks)}`);
  }

  console.log('Endpoint checks passed:', {
    healthStatus: health.response.status,
    metricsStatus: metrics.response.status,
    checks,
  });
}

/** Syntax-check the main modules, run the HIL test file (npm run test:hil), then the live endpoint checks when RELEASE_GATE_BASE_URL is set. */
async function main() {
  console.log('Running release gate checks...');

  runCommand('node --check src/server.js');
  runCommand('node --check src/lora_bridge.js');
  runCommand('node --check src/coverage.js');
  runCommand('node --check src/mission.js');
  runCommand('npm run test:hil');

  if (BASE_URL) {
    await runEndpointChecks();
  } else {
    console.log('Skipping live endpoint checks (set RELEASE_GATE_BASE_URL and RELEASE_GATE_APP_API_KEY to enable).');
  }

  console.log('RELEASE GATE: PASS');
}

main().catch((error) => {
  console.error('RELEASE GATE: FAIL');
  console.error(error.message || error);
  process.exit(1);
});
