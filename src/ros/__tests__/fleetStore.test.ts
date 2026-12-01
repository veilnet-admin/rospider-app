import { addRobot, parseFleet, removeRobot, serializeFleet, updateRobot, validateDraft, type RobotEntry } from '../fleetStore'

const spider: RobotEntry = { id: 'a', name: 'Spider', type: 'spider', host: '192.168.4.9', bridgePort: 9090, videoPort: 8080 }
const orin: RobotEntry = { id: 'b', name: 'ROSOrin', type: 'rosorin-mecanum', host: '192.168.4.186', bridgePort: 9090, videoPort: 8080 }

const form = (over: Partial<Record<string, string>> = {}) => ({
  name: 'Spider',
  type: 'spider' as const,
  host: '192.168.4.9',
  bridgePort: '9090',
  videoPort: '8080',
  ...over,
})

describe('validateDraft', () => {
  it('accepts a well-formed robot and trims it', () => {
    const result = validateDraft(form({ name: '  Spider ', host: ' 192.168.4.9 ' }), [])
    expect(result).toEqual({
      ok: true,
      draft: { name: 'Spider', type: 'spider', host: '192.168.4.9', bridgePort: 9090, videoPort: 8080 },
    })
  })

  it('accepts a host name', () => {
    expect(validateDraft(form({ host: 'rospider.local' }), []).ok).toBe(true)
  })

  it('names every field that is wrong', () => {
    const result = validateDraft(form({ name: ' ', host: 'http://x', bridgePort: '0', videoPort: '70000' }), [])
    expect(result.ok).toBe(false)
    if (result.ok) return
    expect(Object.keys(result.errors).sort()).toEqual(['bridgePort', 'host', 'name', 'videoPort'])
  })

  it('refuses a robot already in the fleet at the same address and port', () => {
    const result = validateDraft(form(), [spider, orin])
    expect(result.ok).toBe(false)
    if (result.ok) return
    expect(result.errors.host).toMatch(/already/i)
  })

  it('lets a robot being edited keep its own address', () => {
    expect(validateDraft(form({ name: 'Renamed' }), [spider, orin], 'a').ok).toBe(true)
  })
})

describe('fleet list', () => {
  it('adds, updates and removes by id, keeping order', () => {
    let list = addRobot([], { name: 'Spider', type: 'spider', host: '192.168.4.9', bridgePort: 9090, videoPort: 8080 }, 'a')
    list = addRobot(list, { name: 'ROSOrin', type: 'rosorin-mecanum', host: '192.168.4.186', bridgePort: 9090, videoPort: 8080 }, 'b')
    expect(list).toEqual([spider, orin])

    list = updateRobot(list, 'a', { ...spider, name: 'Legs' })
    expect(list.map((r) => r.name)).toEqual(['Legs', 'ROSOrin'])
    expect(list[0].id).toBe('a')

    expect(removeRobot(list, 'a')).toEqual([orin])
  })

  it('round-trips through storage', () => {
    expect(parseFleet(serializeFleet([spider, orin]))).toEqual([spider, orin])
  })

  it('reads nothing stored, or anything unreadable, as an empty fleet', () => {
    expect(parseFleet(null)).toEqual([])
    expect(parseFleet('not json')).toEqual([])
    expect(parseFleet('{"a":1}')).toEqual([])
  })

  it('drops stored entries that are malformed or of an unknown type', () => {
    const raw = JSON.stringify([spider, { ...orin, type: 'tank' }, { id: 'c', name: 'x' }])
    expect(parseFleet(raw)).toEqual([spider])
  })
})
