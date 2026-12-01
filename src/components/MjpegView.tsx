import { useEffect, useMemo, useState } from 'react'
import { WebView, type WebViewMessageEvent } from 'react-native-webview'
import { Button, Text, View, YStack } from 'tamagui'

import { colorTokens } from '@/theme/palettes'

type Props = {
  url: string
  // a depth stream laid over the picture, scaled exactly as the picture is, and colored
  overlayUrl?: string
  // the depth overlay could not be loaded
  onOverlayError?: () => void
  // normalized image coordinates of a tap, 0..1
  onTap?: (x: number, y: number) => void
  // a small tile: no retry button, it retries on its own
  compact?: boolean
  // 'cover' fills the box and crops the edges; 'contain' (the default) shows the whole picture
  fit?: 'contain' | 'cover'
  // change it to reload the stream, e.g. when the robot's link comes back
  reloadKey?: string | number
}

// web_video_server squeezes mono16 depth (mm) into 8 bits by about /256, so a
// room-scale scene arrives as levels 0-15: near black. This filter stretches
// each level into one 256 mm band and colors it: no reading is transparent, red
// is near, and the last colour is 3.84 m and beyond.
export const DEPTH_BAND_MM = 256
export const DEPTH_COLORS = [
  '#7a0403', '#b31e05', '#db3a0b', '#f2650f', '#fb8f22', '#f6b734', '#e2d838', '#b6f13a',
  '#7efc54', '#42f293', '#1fd8c4', '#28b5ec', '#3f8bf8', '#4660d9', '#3e3891',
]
const DEPTH_FILTER = `<svg width="0" height="0" style="position:absolute"><filter id="depth" color-interpolation-filters="sRGB">
<feComponentTransfer><feFuncR type="linear" slope="16"/><feFuncG type="linear" slope="16"/><feFuncB type="linear" slope="16"/></feComponentTransfer>
<feColorMatrix type="matrix" values="1 0 0 0 0 0 1 0 0 0 0 0 1 0 0 64 0 0 0 0"/>
<feComponentTransfer>
<feFuncR type="discrete" tableValues="0 0.478 0.702 0.859 0.949 0.984 0.965 0.886 0.714 0.494 0.259 0.122 0.157 0.247 0.275 0.243"/>
<feFuncG type="discrete" tableValues="0 0.016 0.118 0.227 0.396 0.561 0.718 0.847 0.945 0.988 0.949 0.847 0.71 0.545 0.376 0.22"/>
<feFuncB type="discrete" tableValues="0 0.012 0.02 0.043 0.059 0.133 0.204 0.22 0.227 0.329 0.576 0.769 0.925 0.973 0.851 0.569"/>
</feComponentTransfer></filter></svg>`

// how much of the picture shows through the depth overlay
const OVERLAY_OPACITY = 0.5
const COMPACT_RETRY_MS = 5000

// web_video_server streams multipart MJPEG, which an <img> in a WebView renders natively
export function MjpegView({ url, overlayUrl, onOverlayError, onTap, compact, fit = 'contain', reloadKey }: Props) {
  const [attempt, setAttempt] = useState(0)
  const stream = `${url}#${overlayUrl ?? ''}#${reloadKey ?? ''}#${attempt}`
  // a failure belongs to the stream that failed, not to whatever this view shows next
  const [failedStream, setFailedStream] = useState<string | null>(null)
  const failed = failedStream === stream

  // a small tile has no Retry button: it tries again on its own
  useEffect(() => {
    if (!failed || !compact) return
    const timer = setTimeout(() => setAttempt((n) => n + 1), COMPACT_RETRY_MS)
    return () => clearTimeout(timer)
  }, [failed, compact])

  // the overlay is scaled exactly as the picture is: both robots' depth and colour
  // streams share one frame size, but the two cameras sit a little apart, so near
  // the edges the colors can be a few centimetres off
  const html = useMemo(
    () => `<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<style>html,body{margin:0;height:100%;background:${colorTokens.video};overflow:hidden}
#w{position:relative;width:100vw;height:100vh;line-height:0}#v,#d{position:absolute;left:0;top:0;width:100%;height:100%;object-fit:${fit}}
#d{opacity:${OVERLAY_OPACITY};filter:url(#depth);pointer-events:none}</style>
</head><body>${overlayUrl ? DEPTH_FILTER : ''}<div id="w"><img id="v" src="${url}">${overlayUrl ? `<img id="d" src="${overlayUrl}">` : ''}</div>
<script>
var v=document.getElementById('v'),d=document.getElementById('d');
function post(m){window.ReactNativeWebView.postMessage(JSON.stringify(m))}
function shown(){var r=v.getBoundingClientRect(),iw=v.naturalWidth,ih=v.naturalHeight;if(!iw||!ih)return r;var k=(${fit === 'cover' ? 'Math.max' : 'Math.min'})(r.width/iw,r.height/ih),w=iw*k,h=ih*k;return{left:r.left+(r.width-w)/2,top:r.top+(r.height-h)/2,width:w,height:h}}
v.addEventListener('click',function(e){var r=shown(),x=(e.clientX-r.left)/r.width,y=(e.clientY-r.top)/r.height;if(x<0||x>1||y<0||y>1)return;post({x:x,y:y})});
v.onerror=function(){vFailed=true;post({error:true})};
// a depth stream counts as missing only once the picture itself shows: on a lost link both
// fail, and the picture's failure replaces this page. A picture that has not shown in 20 s
// is a stalled stream, and the check gives up. (A multipart image need not fire 'load'.)
var vFailed=false;
if(d)d.onerror=function(){var n=0,t=setInterval(function(){n++;if(vFailed||n>40){clearInterval(t);return}if(v.naturalWidth>0){clearInterval(t);post({overlayError:true})}},500)};
</script></body></html>`,
    [url, overlayUrl, fit]
  )

  const onMessage = (event: WebViewMessageEvent) => {
    let data: { x?: number; y?: number; error?: boolean; overlayError?: boolean }
    try {
      data = JSON.parse(event.nativeEvent.data)
    } catch {
      return
    }
    if (data.error) setFailedStream(stream)
    else if (data.overlayError) onOverlayError?.()
    else if (onTap && data.x !== undefined && data.y !== undefined) onTap(data.x, data.y)
  }

  if (failed) {
    return (
      <YStack flex={1} items="center" justify="center" gap="3" bg="video">
        <Text fontSize={compact ? 'sm' : 'base'} color="white" opacity={0.75}>
          No video from the robot
        </Text>
        {compact ? null : (
          <Button size="sm" onPress={() => setAttempt((n) => n + 1)}>
            Retry
          </Button>
        )}
      </YStack>
    )
  }

  return (
    <View flex={1} bg="video">
      <WebView
        key={stream}
        source={{ html }}
        originWhitelist={['*']}
        mixedContentMode="always"
        scrollEnabled={false}
        overScrollMode="never"
        style={{ flex: 1, backgroundColor: 'transparent' }}
        onMessage={onMessage}
      />
    </View>
  )
}
