package org.veilnet.vslam

import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

class VslamMapRenderer : GLSurfaceView.Renderer {
  @Volatile var robotId: String = ""
  @Volatile var followRobot: Boolean = true

  private val camLock = Any()
  // Always top-down 3rd-person game camera (~55 deg above horizontal looking DOWN onto the floor, Z up)
  private val topDownPitch = 0.96f
  private var camYaw = 0f
  private var camTargetX = 0f
  private var camTargetY = 0f
  private var camDist = 5.5f

  private var width = 1
  private var height = 1
  private var lastFrameNs = 0L
  private var lastSnapshotVersion = -1L
  private var lastPollNs = 0L

  // Live robot pose (world frame, Z up)
  private var robotX = 0f
  private var robotY = 0f
  private var robotZ = 0.12f
  private var robotYaw = 0f

  // GL programs and buffers
  private var pointProgram = 0
  private var lineProgram = 0
  private var pointMvpLoc = 0
  private var pointScaleLoc = 0
  private var lineMvpLoc = 0
  private var lineColorLoc = 0

  private var gridBuffer: FloatBuffer? = null
  private var gridVertCount = 0

  private var pointPosBuffer: FloatBuffer? = null
  private var pointColBuffer: ByteBuffer? = null
  private var pointCount = 0

  private var trajBuffer: FloatBuffer? = null
  private var trajCount = 0

  private var loopBuffer: FloatBuffer? = null
  private var loopVertCount = 0

  private val robotFrustumFloats = FloatArray(16 * 3)
  private val robotFrustumBuffer: FloatBuffer = ByteBuffer.allocateDirect(robotFrustumFloats.size * 4)
    .order(ByteOrder.nativeOrder()).asFloatBuffer()

  private val projMatrix = FloatArray(16)
  private val viewMatrix = FloatArray(16)
  private val mvpMatrix = FloatArray(16)

  fun setFollow(on: Boolean) {
    followRobot = on
  }

  fun panByPixels(dx: Float, dy: Float) {
    synchronized(camLock) {
      val panScale = camDist * 0.0016f
      val fwdX = cos(camYaw)
      val fwdY = sin(camYaw)
      val rightX = fwdY
      val rightY = -fwdX
      camTargetX += (-dx * rightX + dy * fwdX) * panScale
      camTargetY += (-dx * rightY + dy * fwdY) * panScale
    }
  }

  fun zoomByScale(scaleFactor: Float) {
    if (scaleFactor <= 0f) return
    synchronized(camLock) {
      camDist = max(2.2f, min(18.0f, camDist / scaleFactor))
    }
  }

  override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
    GLES30.glClearColor(0.020f, 0.024f, 0.031f, 1.0f) // #050608 matching colorTokens.video
    GLES30.glEnable(GLES30.GL_DEPTH_TEST)
    GLES30.glDepthFunc(GLES30.GL_LEQUAL)
    GLES30.glEnable(GLES30.GL_BLEND)
    GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)

    pointProgram = buildProgram(POINT_VS, POINT_FS)
    pointMvpLoc = GLES30.glGetUniformLocation(pointProgram, "uMvp")
    pointScaleLoc = GLES30.glGetUniformLocation(pointProgram, "uPointScale")

    lineProgram = buildProgram(LINE_VS, LINE_FS)
    lineMvpLoc = GLES30.glGetUniformLocation(lineProgram, "uMvp")
    lineColorLoc = GLES30.glGetUniformLocation(lineProgram, "uColor")

    buildGrid()
    lastFrameNs = System.nanoTime()
  }

  override fun onSurfaceChanged(gl: GL10?, w: Int, h: Int) {
    width = max(1, w)
    height = max(1, h)
    GLES30.glViewport(0, 0, width, height)
    val aspect = width.toFloat() / height.toFloat()
    Matrix.perspectiveM(projMatrix, 0, 50f, aspect, 0.1f, 60f)
  }

  override fun onDrawFrame(gl: GL10?) {
    val now = System.nanoTime()
    val dt = if (lastFrameNs > 0L) min(0.1f, (now - lastFrameNs) * 1e-9f) else 0.016f
    lastFrameNs = now

    pollNativeData(now)

    // Update always-top-down 3rd-person chase camera
    val ex: Float
    val ey: Float
    val ez: Float
    val tx: Float
    val ty: Float
    val tz = 0.25f

    synchronized(camLock) {
      if (followRobot) {
        var dYaw = robotYaw - camYaw
        while (dYaw > PI) dYaw -= (2.0 * PI).toFloat()
        while (dYaw < -PI) dYaw += (2.0 * PI).toFloat()
        camYaw += dYaw * min(1f, dt * 5.0f)
        camTargetX += (robotX - camTargetX) * min(1f, dt * 6.5f)
        camTargetY += (robotY - camTargetY) * min(1f, dt * 6.5f)
      }
      val horiz = camDist * cos(topDownPitch)
      val vert = camDist * sin(topDownPitch)
      tx = camTargetX
      ty = camTargetY
      ex = tx - cos(camYaw) * horiz
      ey = ty - sin(camYaw) * horiz
      ez = tz + vert
    }

    // Standard right-handed lookAt with Z up (camera above & behind target looking DOWN)
    Matrix.setLookAtM(viewMatrix, 0, ex, ey, ez, tx, ty, tz, 0f, 0f, 1f)
    Matrix.multiplyMM(mvpMatrix, 0, projMatrix, 0, viewMatrix, 0)

    GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

    // 1. Floor 1 m grid
    gridBuffer?.let { buf ->
      GLES30.glUseProgram(lineProgram)
      GLES30.glUniformMatrix4fv(lineMvpLoc, 1, false, mvpMatrix, 0)
      GLES30.glUniform4f(lineColorLoc, 1f, 1f, 1f, 0.08f)
      GLES30.glLineWidth(1.5f)
      GLES30.glEnableVertexAttribArray(0)
      GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, buf)
      GLES30.glDrawArrays(GLES30.GL_LINES, 0, gridVertCount)
      GLES30.glDisableVertexAttribArray(0)
    }

    // 2. Colored 3D Voxel Point Cloud
    val pPos = pointPosBuffer
    val pCol = pointColBuffer
    if (pointCount > 0 && pPos != null && pCol != null) {
      GLES30.glUseProgram(pointProgram)
      GLES30.glUniformMatrix4fv(pointMvpLoc, 1, false, mvpMatrix, 0)
      GLES30.glUniform1f(pointScaleLoc, height * 0.036f)
      GLES30.glEnableVertexAttribArray(0)
      GLES30.glEnableVertexAttribArray(1)
      GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, pPos)
      GLES30.glVertexAttribPointer(1, 4, GLES30.GL_UNSIGNED_BYTE, true, 0, pCol)
      GLES30.glDrawArrays(GLES30.GL_POINTS, 0, pointCount)
      GLES30.glDisableVertexAttribArray(0)
      GLES30.glDisableVertexAttribArray(1)
    }

    // 3. Trajectory polyline (signal blue #3b8ef5)
    trajBuffer?.let { buf ->
      if (trajCount >= 2) {
        GLES30.glUseProgram(lineProgram)
        GLES30.glUniformMatrix4fv(lineMvpLoc, 1, false, mvpMatrix, 0)
        GLES30.glUniform4f(lineColorLoc, 0.231f, 0.557f, 0.961f, 0.95f)
        GLES30.glLineWidth(4.0f)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, buf)
        GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, trajCount)
        GLES30.glDisableVertexAttribArray(0)
      }
    }

    // 4. Loop closure edges (emerald #34d399)
    loopBuffer?.let { buf ->
      if (loopVertCount >= 2) {
        GLES30.glUseProgram(lineProgram)
        GLES30.glUniformMatrix4fv(lineMvpLoc, 1, false, mvpMatrix, 0)
        GLES30.glUniform4f(lineColorLoc, 0.204f, 0.827f, 0.600f, 0.9f)
        GLES30.glLineWidth(3.5f)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, buf)
        GLES30.glDrawArrays(GLES30.GL_LINES, 0, loopVertCount)
        GLES30.glDisableVertexAttribArray(0)
      }
    }

    // 5. Robot marker & camera frustum
    drawRobotFrustum()
  }

  private fun pollNativeData(nowNs: Long) {
    // Poll at ~15 Hz max so GL stays 60 FPS with minimal lock contention
    if (nowNs - lastPollNs < 66_000_000L) return
    lastPollNs = nowNs

    val id = robotId
    if (id.isEmpty()) return
    val session = VslamSessionManager.get(id) ?: return

    // Always pull fresh robot pose for smooth 60 FPS chase camera
    val stats = session.getStats()
    robotX = stats[7]
    robotY = stats[8]
    robotZ = stats[9]
    robotYaw = stats[10]

    val raw = session.getRenderSnapshot(lastSnapshotVersion) ?: return
    val bb = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)
    if (raw.size < 8 + 4 + 4 + 4 + 48) return

    val ver = bb.long
    val numPts = bb.int
    val numTraj = bb.int
    val numLoopVerts = bb.int

    // Skip robotPose 12 floats (already updated from stats, or compute yaw directly)
    val r00 = bb.float; bb.float; bb.float
    val r10 = bb.float; bb.float; bb.float
    bb.float; bb.float; bb.float
    robotX = bb.float
    robotY = bb.float
    robotZ = bb.float
    robotYaw = atan2(r10, r00)

    val posBytes = numPts * 3 * 4
    val colBytes = numPts * 4
    val trajBytes = numTraj * 3 * 4
    val loopBytes = numLoopVerts * 3 * 4
    if (bb.remaining() < posBytes + colBytes + trajBytes + loopBytes) return

    if (numPts > 0) {
      val posBuf = ByteBuffer.allocateDirect(posBytes).order(ByteOrder.nativeOrder())
      posBuf.put(raw, bb.position(), posBytes)
      posBuf.position(0)
      pointPosBuffer = posBuf.asFloatBuffer()
      bb.position(bb.position() + posBytes)

      val colBuf = ByteBuffer.allocateDirect(colBytes).order(ByteOrder.nativeOrder())
      colBuf.put(raw, bb.position(), colBytes)
      colBuf.position(0)
      pointColBuffer = colBuf
      bb.position(bb.position() + colBytes)
      pointCount = numPts
    } else {
      pointCount = 0
    }

    if (numTraj > 0) {
      val tBuf = ByteBuffer.allocateDirect(trajBytes).order(ByteOrder.nativeOrder())
      tBuf.put(raw, bb.position(), trajBytes)
      tBuf.position(0)
      trajBuffer = tBuf.asFloatBuffer()
      bb.position(bb.position() + trajBytes)
      trajCount = numTraj
    } else {
      trajCount = 0
    }

    if (numLoopVerts > 0) {
      val lBuf = ByteBuffer.allocateDirect(loopBytes).order(ByteOrder.nativeOrder())
      lBuf.put(raw, bb.position(), loopBytes)
      lBuf.position(0)
      loopBuffer = lBuf.asFloatBuffer()
      loopVertCount = numLoopVerts
    } else {
      loopVertCount = 0
    }

    lastSnapshotVersion = ver
  }

  private fun drawRobotFrustum() {
    val c = cos(robotYaw)
    val s = sin(robotYaw)
    val ox = robotX
    val oy = robotY
    val oz = robotZ + 0.12f

    fun toWorld(lx: Float, ly: Float, lz: Float): Triple<Float, Float, Float> {
      return Triple(ox + lx * c - ly * s, oy + lx * s + ly * c, oz + lz)
    }

    val p0 = toWorld(0.65f, 0.38f, 0.22f)
    val p1 = toWorld(0.65f, -0.38f, 0.22f)
    val p2 = toWorld(0.65f, -0.38f, -0.18f)
    val p3 = toWorld(0.65f, 0.38f, -0.18f)

    // 8 line segments = 16 vertices (4 rays from robot + 4 frustum rectangle edges)
    val segs = arrayOf(
      Triple(ox, oy, oz), p0,
      Triple(ox, oy, oz), p1,
      Triple(ox, oy, oz), p2,
      Triple(ox, oy, oz), p3,
      p0, p1,
      p1, p2,
      p2, p3,
      p3, p0,
    )
    var idx = 0
    for (pt in segs) {
      robotFrustumFloats[idx++] = pt.first
      robotFrustumFloats[idx++] = pt.second
      robotFrustumFloats[idx++] = pt.third
    }
    robotFrustumBuffer.position(0)
    robotFrustumBuffer.put(robotFrustumFloats)
    robotFrustumBuffer.position(0)

    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(lineMvpLoc, 1, false, mvpMatrix, 0)
    GLES30.glUniform4f(lineColorLoc, 0.376f, 0.647f, 0.980f, 0.95f)
    GLES30.glLineWidth(3.0f)
    GLES30.glEnableVertexAttribArray(0)
    GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, robotFrustumBuffer)
    GLES30.glDrawArrays(GLES30.GL_LINES, 0, 16)
    GLES30.glDisableVertexAttribArray(0)
  }

  private fun buildGrid() {
    val half = 10
    val lines = (half * 2 + 1) * 2
    val verts = FloatArray(lines * 2 * 3)
    var i = 0
    for (g in -half..half) {
      val gf = g.toFloat()
      verts[i++] = gf; verts[i++] = -half.toFloat(); verts[i++] = 0f
      verts[i++] = gf; verts[i++] = half.toFloat(); verts[i++] = 0f
      verts[i++] = -half.toFloat(); verts[i++] = gf; verts[i++] = 0f
      verts[i++] = half.toFloat(); verts[i++] = gf; verts[i++] = 0f
    }
    gridVertCount = lines * 2
    gridBuffer = ByteBuffer.allocateDirect(verts.size * 4)
      .order(ByteOrder.nativeOrder()).asFloatBuffer().apply {
        put(verts)
        position(0)
      }
  }

  private fun compileShader(type: Int, src: String): Int {
    val shader = GLES30.glCreateShader(type)
    GLES30.glShaderSource(shader, src)
    GLES30.glCompileShader(shader)
    return shader
  }

  private fun buildProgram(vs: String, fs: String): Int {
    val prog = GLES30.glCreateProgram()
    GLES30.glAttachShader(prog, compileShader(GLES30.GL_VERTEX_SHADER, vs))
    GLES30.glAttachShader(prog, compileShader(GLES30.GL_FRAGMENT_SHADER, fs))
    GLES30.glLinkProgram(prog)
    return prog
  }

  companion object {
    private const val POINT_VS = """#version 300 es
      layout(location = 0) in vec3 aPos;
      layout(location = 1) in vec4 aColor;
      uniform mat4 uMvp;
      uniform float uPointScale;
      out vec4 vColor;
      void main() {
        gl_Position = uMvp * vec4(aPos, 1.0);
        gl_PointSize = clamp(uPointScale / max(gl_Position.w, 0.5), 3.0, 14.0);
        vColor = aColor;
      }
    """

    private const val POINT_FS = """#version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
        fragColor = vColor;
      }
    """

    private const val LINE_VS = """#version 300 es
      layout(location = 0) in vec3 aPos;
      uniform mat4 uMvp;
      void main() {
        gl_Position = uMvp * vec4(aPos, 1.0);
      }
    """

    private const val LINE_FS = """#version 300 es
      precision mediump float;
      uniform vec4 uColor;
      out vec4 fragColor;
      void main() {
        fragColor = uColor;
      }
    """
  }
}
