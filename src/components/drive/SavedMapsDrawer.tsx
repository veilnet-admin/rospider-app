import { useEffect, useRef, useState } from 'react'
import { ScrollView, TextInput } from 'react-native'
import { Text, View, XStack, YStack } from 'tamagui'

import { CloseIcon } from '@/components/icons'
import { GLASS, GLASS_BORDER } from '@/components/Overlay'
import { Mono, PanelTitle } from '@/components/Panel'
import { useVslamState } from '@/ros/FleetProvider'
import type { RobotSession } from '@/ros/session'
import { formatVoxelCount } from '@/ros/vslam'
import { colorTokens } from '@/theme/palettes'

type Props = {
  session: RobotSession
  onBusyChange?: (busy: boolean) => void
  onClose: () => void
}

function formatSavedTime(ms: number) {
  if (!ms) return ''
  const d = new Date(ms)
  return d.toLocaleDateString(undefined, { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' })
}

export function SavedMapsDrawer({ session, onBusyChange, onClose }: Props) {
  const vslam = useVslamState(session)
  const defaultName = `${session.entry.name} Map`
  const [name, setName] = useState(defaultName)
  const [busy, setBusy] = useState(false)
  const [confirmDeleteId, setConfirmDeleteId] = useState<string | null>(null)
  const [message, setMessage] = useState<{ text: string; error?: boolean } | null>(null)
  const mounted = useRef(true)

  useEffect(() => {
    mounted.current = true
    session.vslam.refreshMaps().catch(() => {})
    return () => {
      mounted.current = false
      onBusyChange?.(false)
    }
  }, [session, onBusyChange])

  useEffect(() => {
    if (!confirmDeleteId) return
    const timer = setTimeout(() => setConfirmDeleteId(null), 3000)
    return () => clearTimeout(timer)
  }, [confirmDeleteId])

  const updateBusy = (next: boolean) => {
    if (!mounted.current) return
    setBusy(next)
    onBusyChange?.(next)
  }

  const notify = (text: string, error = false) => {
    if (mounted.current) setMessage({ text, error })
  }

  const resolvedName = () => name.trim() || defaultName

  const handleSave = async () => {
    if (busy) return
    updateBusy(true)
    try {
      const saved = await session.vslam.saveMap(resolvedName())
      notify(`Saved "${saved.name}" (${formatVoxelCount(saved.voxelCount)} voxels)`)
    } catch (e) {
      notify(e instanceof Error ? e.message : 'Save failed', true)
    } finally {
      updateBusy(false)
    }
  }

  const handleExport = async (mapId: string | null, baseName: string) => {
    if (busy) return
    updateBusy(true)
    try {
      const dest = await session.vslam.exportPly(mapId, baseName.trim() || defaultName)
      notify(`Exported ${dest}`)
    } catch (e) {
      notify(e instanceof Error ? e.message : 'Export failed', true)
    } finally {
      updateBusy(false)
    }
  }

  const handleLoad = async (mapId: string, mapName: string) => {
    if (busy) return
    updateBusy(true)
    try {
      const ok = await session.vslam.loadMap(mapId)
      notify(ok ? `Loaded "${mapName}"` : `Could not load "${mapName}"`, !ok)
    } catch (e) {
      notify(e instanceof Error ? e.message : 'Load failed', true)
    } finally {
      updateBusy(false)
    }
  }

  const handleDelete = async (mapId: string) => {
    if (busy) return
    if (confirmDeleteId !== mapId) {
      setConfirmDeleteId(mapId)
      return
    }
    setConfirmDeleteId(null)
    updateBusy(true)
    try {
      await session.vslam.deleteMap(mapId)
      notify('Map deleted')
    } catch (e) {
      notify(e instanceof Error ? e.message : 'Delete failed', true)
    } finally {
      updateBusy(false)
    }
  }

  return (
    <YStack
      theme="dark"
      position="absolute"
      t={16}
      r={16}
      b={16}
      w={348}
      p="4"
      gap="3.5"
      rounded="2xl"
      bg="rgba(10, 12, 16, 0.92)"
      borderWidth={1}
      borderColor={GLASS_BORDER}
      z={25}
    >
      <XStack items="center" justify="space-between">
        <Text fontSize="lg" fontWeight="600">
          Saved Maps
        </Text>
        <View w={40} h={40} items="center" justify="center" rounded="lg" role="button" aria-label="Close saved maps" onPress={onClose}>
          <CloseIcon color={colorTokens['surface-300']} />
        </View>
      </XStack>

      <YStack p="3" gap="2.5" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER}>
        <PanelTitle>Current session · {formatVoxelCount(vslam.stats.voxelCount)} voxels</PanelTitle>
        <XStack gap="2">
          <TextInput
            value={name}
            onChangeText={setName}
            placeholder="Map name"
            placeholderTextColor={colorTokens['surface-500']}
            editable={!busy}
            style={{
              flex: 1,
              height: 44,
              paddingHorizontal: 12,
              borderRadius: 10,
              backgroundColor: colorTokens['surface-950'],
              borderWidth: 1,
              borderColor: 'rgba(255,255,255,0.14)',
              color: colorTokens.white,
              fontSize: 14,
            }}
          />
          <View
            h={44}
            px="4"
            items="center"
            justify="center"
            rounded="lg"
            bg="accent-background"
            opacity={busy || vslam.stats.voxelCount === 0 ? 0.5 : 1}
            role="button"
            aria-disabled={busy || vslam.stats.voxelCount === 0}
            onPress={busy || vslam.stats.voxelCount === 0 ? undefined : handleSave}
          >
            <Text fontSize="sm" fontWeight="600" color="accent-color">
              Save
            </Text>
          </View>
        </XStack>
        <View
          h={40}
          items="center"
          justify="center"
          rounded="lg"
          bg="rgba(255,255,255,0.09)"
          opacity={busy || vslam.stats.voxelCount === 0 ? 0.5 : 1}
          role="button"
          aria-disabled={busy || vslam.stats.voxelCount === 0}
          onPress={busy || vslam.stats.voxelCount === 0 ? undefined : () => handleExport(null, resolvedName())}
        >
          <Text fontSize="sm" fontWeight="600">
            Export Current as .PLY
          </Text>
        </View>
      </YStack>

      <ScrollView style={{ flex: 1 }} contentContainerStyle={{ gap: 10 }}>
        {vslam.savedMaps.length === 0 ? (
          <YStack p="4" items="center">
            <Text fontSize="sm" opacity={0.6}>
              No maps saved on this tablet yet.
            </Text>
          </YStack>
        ) : (
          vslam.savedMaps.map((m) => {
            const confirmingDel = confirmDeleteId === m.id
            return (
              <YStack key={m.id} p="3" gap="2" rounded="xl" bg={GLASS} borderWidth={1} borderColor={GLASS_BORDER} opacity={busy ? 0.55 : 1}>
                <Text fontSize="base" fontWeight="600">
                  {m.name}
                </Text>
                <XStack gap="1.5" flexWrap="wrap">
                  <Mono fontSize="xs" opacity={0.68}>
                    {formatVoxelCount(m.voxelCount)} voxels
                  </Mono>
                  <Text fontSize="xs" opacity={0.5}>
                    ·
                  </Text>
                  <Text fontSize="xs" opacity={0.68}>
                    {formatSavedTime(m.savedAt)}
                  </Text>
                </XStack>
                <XStack gap="1.5" mt="1">
                  <View
                    flex={1}
                    h={36}
                    items="center"
                    justify="center"
                    rounded="lg"
                    bg="accent-background"
                    role="button"
                    aria-disabled={busy}
                    onPress={busy ? undefined : () => handleLoad(m.id, m.name)}
                  >
                    <Text fontSize="xs" fontWeight="600" color="accent-color">
                      Load
                    </Text>
                  </View>
                  <View
                    flex={1}
                    h={36}
                    items="center"
                    justify="center"
                    rounded="lg"
                    bg="rgba(255,255,255,0.10)"
                    role="button"
                    aria-disabled={busy}
                    onPress={busy ? undefined : () => handleExport(m.id, m.name)}
                  >
                    <Text fontSize="xs" fontWeight="600">
                      Export .PLY
                    </Text>
                  </View>
                  <View
                    h={36}
                    px="3"
                    items="center"
                    justify="center"
                    rounded="lg"
                    bg={confirmingDel ? 'stop-700' : 'rgba(180,64,12,0.28)'}
                    role="button"
                    aria-disabled={busy}
                    onPress={busy ? undefined : () => handleDelete(m.id)}
                  >
                    <Text fontSize="xs" fontWeight="600" color={confirmingDel ? 'white' : 'stop-300'}>
                      {confirmingDel ? 'Confirm?' : 'Del'}
                    </Text>
                  </View>
                </XStack>
              </YStack>
            )
          })
        )}
      </ScrollView>

      {message ? (
        <YStack
          p="2.5"
          rounded="lg"
          bg={message.error ? 'rgba(180,64,12,0.3)' : 'rgba(6,78,59,0.55)'}
          borderWidth={1}
          borderColor={message.error ? 'stop-600' : 'ok-600'}
        >
          <Text fontSize="xs" color={message.error ? 'stop-200' : 'ok-200'}>
            {message.text}
          </Text>
        </YStack>
      ) : null}
    </YStack>
  )
}
