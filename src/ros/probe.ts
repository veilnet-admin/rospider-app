import { createRobot } from './commands'
import { PROFILES, detectType, type RobotType } from './profiles'
import type { BridgeLike } from './session'

// The add-robot card's checks: a short-lived link to the robot, its video
// server, and whether its topics match the type picked.

export type Check = { ok: boolean; detail: string }
export type ProbeResult = { bridge: Check; video: Check; type: Check }

type Target = { host: string; bridgePort: number; videoPort: number; type: RobotType }

const CONNECT_TIMEOUT_MS = 4000
const VIDEO_TIMEOUT_MS = 3000

function waitConnected(bridge: BridgeLike): Promise<boolean> {
  return new Promise((resolve) => {
    const timer = setTimeout(() => done(false), CONNECT_TIMEOUT_MS)
    const off = bridge.onStatus((status) => {
      if (status === 'connected') done(true)
      else if (status === 'disconnected') done(false)
    })
    function done(ok: boolean) {
      clearTimeout(timer)
      off()
      resolve(ok)
    }
  })
}

async function checkVideo(target: Target, fetchFn: typeof fetch): Promise<Check> {
  const controller = new AbortController()
  const timer = setTimeout(() => controller.abort(), VIDEO_TIMEOUT_MS)
  try {
    const res = await fetchFn(`http://${target.host}:${target.videoPort}/`, { signal: controller.signal })
    const html = await res.text()
    const feeds = html.split('stream?topic=').length - 1
    return { ok: true, detail: `${feeds} feeds` }
  } catch {
    return { ok: false, detail: 'Not reachable' }
  } finally {
    clearTimeout(timer)
  }
}

export async function probeRobot(target: Target, makeBridge: () => BridgeLike, fetchFn: typeof fetch = fetch): Promise<ProbeResult> {
  const bridge = makeBridge()
  bridge.autoReconnect = false
  const connected = waitConnected(bridge)
  bridge.connect(`ws://${target.host}:${target.bridgePort}`)
  const [linked, video] = await Promise.all([connected, checkVideo(target, fetchFn)])

  let type: Check = { ok: false, detail: 'Not checked' }
  if (linked) {
    try {
      const { topics } = await createRobot(bridge, PROFILES[target.type]).topics()
      const seen = detectType(topics)
      type = seen === target.type ? { ok: true, detail: PROFILES[seen].label } : { ok: false, detail: `Looks like a ${PROFILES[seen].label}` }
    } catch {
      type = { ok: false, detail: 'No answer' }
    }
  }
  bridge.disconnect()
  return {
    bridge: linked ? { ok: true, detail: `ws :${target.bridgePort}` } : { ok: false, detail: 'Not reachable' },
    video,
    type,
  }
}
