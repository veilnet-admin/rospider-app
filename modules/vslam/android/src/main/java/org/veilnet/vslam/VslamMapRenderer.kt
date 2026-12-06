package org.veilnet.vslam

import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.util.Log
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

class VslamMapRenderer : GLSurfaceView.Renderer {
  @Volatile var followRobot: Boolean = true
  @Volatile private var showLidar: Boolean = true

  private val camLock = Any()
  @Volatile private var activeRobotId: String = ""
  private var renderedRobotId: String = ""

  // Always top-down 3rd-person game camera (~55 deg above horizontal looking DOWN onto floor, Z up)
  private val topDownPitch = 0.96f
  private var camYaw = 0f
  private var camTargetX = 0f
  private var camTargetY = 0f
  private var camDist = 5.5f

  private var width = 1
  private var height = 1
  private var lastFrameNs = 0L
  private var lastSnapshotVersion = -1L
  private var lastStaticVersion = -1L
  private var lastPollNs = 0L

  private var robotX = 0f
  private var robotY = 0f
  private var robotZ = 0.12f
  private var robotYaw = 0f

  // Shaders & GPU VBO handles
  private var pointProgram = 0
  private var lineProgram = 0
  private var lidarProgram = 0
  private var pointMvpLoc = 0
  private var pointScaleLoc = 0
  private var lineMvpLoc = 0
  private var lineColorLoc = 0
  private var lidarMvpLoc = 0
  private var lidarScaleLoc = 0
  private var lidarColorLoc = 0

  // 0=grid, 1=staticPos, 2=staticCol, 3=activePos, 4=activeCol, 5=traj, 6=loops, 7=frustum, 8=lidarRing
  private val vbos = IntArray(9)
  private var gridVertCount = 0
  private var staticPointCount = 0
  private var activePointCount = 0
  private var trajCount = 0
  private var loopVertCount = 0
  private var lidarPointCount = 0

  // Reusable off-heap upload scratch buffer capped at 4 MB for fast active submap updates;
  // larger rare static uploads use a transient direct buffer so tens of MB are not pinned idle.
  private var scratchByteBuf: ByteBuffer = ByteBuffer.allocateDirect(65536).order(ByteOrder.nativeOrder())

  private val frustumFloats = FloatArray(16 * 3)
  private val frustumBuffer: FloatBuffer = ByteBuffer.allocateDirect(frustumFloats.size * 4)
    .order(ByteOrder.nativeOrder()).asFloatBuffer()

  private val projMatrix = FloatArray(16)
  private val viewMatrix = FloatArray(16)
  private val mvpMatrix = FloatArray(16)

  fun setRobotId(id: String) {
    activeRobotId = id
  }

  fun setFollow(on: Boolean) {
    followRobot = on
  }

  fun setShowLidar(on: Boolean) {
    showLidar = on
  }

  fun panByPixels(dx: Float, dy: Float) {
    if (!dx.isFinite() || !dy.isFinite()) return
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
    if (!scaleFactor.isFinite() || scaleFactor <= 0f) return
    synchronized(camLock) {
      camDist = max(2.2f, min(18.0f, camDist / scaleFactor))
    }
  }

  override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
    GLES30.glClearColor(0.020f, 0.024f, 0.031f, 1.0f)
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

    lidarProgram = buildProgram(LIDAR_VS, LIDAR_FS)
    lidarMvpLoc = GLES30.glGetUniformLocation(lidarProgram, "uMvp")
    lidarScaleLoc = GLES30.glGetUniformLocation(lidarProgram, "uPointScale")
    lidarColorLoc = GLES30.glGetUniformLocation(lidarProgram, "uColor")

    GLES30.glGenBuffers(vbos.size, vbos, 0)
    uploadGridVbo()
    renderedRobotId = ""
    lastSnapshotVersion = -1L
    lastStaticVersion = -1L
    staticPointCount = 0
    activePointCount = 0
    trajCount = 0
    loopVertCount = 0
    lidarPointCount = 0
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

    val id = activeRobotId
    if (id != renderedRobotId) {
      renderedRobotId = id
      lastSnapshotVersion = -1L
      lastStaticVersion = -1L
      staticPointCount = 0
      activePointCount = 0
      trajCount = 0
      loopVertCount = 0
      lidarPointCount = 0
      clearVbo(vbos[1], GLES30.GL_STATIC_DRAW)
      clearVbo(vbos[2], GLES30.GL_STATIC_DRAW)
      clearVbo(vbos[3], GLES30.GL_DYNAMIC_DRAW)
      clearVbo(vbos[4], GLES30.GL_DYNAMIC_DRAW)
      clearVbo(vbos[5], GLES30.GL_DYNAMIC_DRAW)
      clearVbo(vbos[6], GLES30.GL_DYNAMIC_DRAW)
      clearVbo(vbos[8], GLES30.GL_DYNAMIC_DRAW)
      robotX = 0f; robotY = 0f; robotZ = 0.12f; robotYaw = 0f
      synchronized(camLock) {
        camTargetX = 0f; camTargetY = 0f; camYaw = 0f
      }
    }

    pollNativeData(now, id)

    val ex: Float
    val ey: Float
    val ez: Float
    val tx: Float
    val ty: Float
    val tz = 0.25f

    synchronized(camLock) {
      if (followRobot && robotX.isFinite() && robotY.isFinite() && robotYaw.isFinite()) {
        val dYaw = atan2(sin(robotYaw - camYaw), cos(robotYaw - camYaw))
        camYaw = atan2(sin(camYaw + dYaw * min(1f, dt * 5.0f)), cos(camYaw + dYaw * min(1f, dt * 5.0f)))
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

    Matrix.setLookAtM(viewMatrix, 0, ex, ey, ez, tx, ty, tz, 0f, 0f, 1f)
    Matrix.multiplyMM(mvpMatrix, 0, projMatrix, 0, viewMatrix, 0)

    GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

    // 1. Floor 1 m grid
    drawLinesVbo(vbos[0], gridVertCount, GLES30.GL_LINES, 1f, 1f, 1f, 0.08f, 1.5f)

    // 2. Colored 3D Voxel Point Cloud (static sealed submaps + live active submap GPU VBOs)
    if ((staticPointCount > 0 || activePointCount > 0) && pointProgram != 0) {
      GLES30.glUseProgram(pointProgram)
      GLES30.glUniformMatrix4fv(pointMvpLoc, 1, false, mvpMatrix, 0)
      GLES30.glUniform1f(pointScaleLoc, height * 0.036f)
      if (staticPointCount > 0) drawPointsVbo(vbos[1], vbos[2], staticPointCount)
      if (activePointCount > 0) drawPointsVbo(vbos[3], vbos[4], activePointCount)
    }

    // 3. Trajectory polyline (#3b8ef5)
    if (trajCount >= 2) {
      drawLinesVbo(vbos[5], trajCount, GLES30.GL_LINE_STRIP, 0.231f, 0.557f, 0.961f, 0.95f, 3.0f)
    }

    // 4. Loop closure edges (#34d399)
    if (loopVertCount >= 2) {
      drawLinesVbo(vbos[6], loopVertCount, GLES30.GL_LINES, 0.204f, 0.827f, 0.600f, 0.9f, 3.0f)
    }

    // 5. Live 360° LiDAR scan ring (#22d3ee)
    if (showLidar && lidarPointCount > 0 && lidarProgram != 0 && vbos[8] != 0) {
      GLES30.glUseProgram(lidarProgram)
      GLES30.glUniformMatrix4fv(lidarMvpLoc, 1, false, mvpMatrix, 0)
      GLES30.glUniform1f(lidarScaleLoc, height * 0.042f)
      GLES30.glUniform4f(lidarColorLoc, 0.133f, 0.827f, 0.933f, 0.95f)
      GLES30.glEnableVertexAttribArray(0)
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbos[8])
      GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
      GLES30.glDrawArrays(GLES30.GL_POINTS, 0, lidarPointCount)
      GLES30.glDisableVertexAttribArray(0)
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    }

    // 6. Robot frustum marker
    drawRobotFrustum()
  }

  private fun drawPointsVbo(posVbo: Int, colVbo: Int, count: Int) {
    if (count <= 0 || posVbo == 0 || colVbo == 0) return
    GLES30.glEnableVertexAttribArray(0)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, posVbo)
    GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
    GLES30.glEnableVertexAttribArray(1)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, colVbo)
    GLES30.glVertexAttribPointer(1, 4, GLES30.GL_UNSIGNED_BYTE, true, 0, 0)
    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)
    GLES30.glDisableVertexAttribArray(0)
    GLES30.glDisableVertexAttribArray(1)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun drawLinesVbo(vboId: Int, count: Int, mode: Int, r: Float, g: Float, b: Float, a: Float, lineWidth: Float) {
    if (count <= 0 || lineProgram == 0 || vboId == 0) return
    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(lineMvpLoc, 1, false, mvpMatrix, 0)
    GLES30.glUniform4f(lineColorLoc, r, g, b, a)
    GLES30.glLineWidth(lineWidth)
    GLES30.glEnableVertexAttribArray(0)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboId)
    GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 0, 0)
    GLES30.glDrawArrays(mode, 0, count)
    GLES30.glDisableVertexAttribArray(0)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun clearVbo(vboId: Int, usage: Int) {
    if (vboId == 0) return
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboId)
    GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, 0, null, usage)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun ensureScratchCapacity(bytes: Int) {
    if (scratchByteBuf.capacity() < bytes) {
      scratchByteBuf = ByteBuffer.allocateDirect(bytes).order(ByteOrder.nativeOrder())
    }
  }

  private fun uploadSliceToVbo(vboId: Int, raw: ByteArray, offset: Int, byteCount: Int, usage: Int) {
    if (byteCount <= 0 || vboId == 0) return
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboId)
    if (byteCount <= MAX_REUSED_SCRATCH_BYTES) {
      ensureScratchCapacity(byteCount)
      scratchByteBuf.clear()
      scratchByteBuf.put(raw, offset, byteCount)
      scratchByteBuf.flip()
      GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, byteCount, scratchByteBuf, usage)
    } else {
      // Allocate GPU storage once and stream in bounded <= 4 MB chunks so large static clouds never
      // allocate transient multi-MB DirectByteBuffers.
      ensureScratchCapacity(MAX_REUSED_SCRATCH_BYTES)
      GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, byteCount, null, usage)
      var written = 0
      while (written < byteCount) {
        val chunk = min(MAX_REUSED_SCRATCH_BYTES, byteCount - written)
        scratchByteBuf.clear()
        scratchByteBuf.put(raw, offset + written, chunk)
        scratchByteBuf.flip()
        GLES30.glBufferSubData(GLES30.GL_ARRAY_BUFFER, written, chunk, scratchByteBuf)
        written += chunk
      }
    }
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun pollNativeData(nowNs: Long, id: String) {
    if (nowNs - lastPollNs < 66_000_000L) return
    lastPollNs = nowNs

    if (id.isEmpty()) return
    val session = VslamSessionManager.get(id) ?: return

    val raw = session.getRenderSnapshot(lastSnapshotVersion, lastStaticVersion)
    if (raw == null) {
      // Snapshot unchanged: update live pose cheaply from lock-free stats
      val stats = session.getStats()
      if (stats.size >= 11 && stats[7].isFinite() && stats[8].isFinite() && stats[9].isFinite() && stats[10].isFinite()) {
        robotX = stats[7]
        robotY = stats[8]
        robotZ = stats[9]
        robotYaw = stats[10]
      }
      return
    }

    val headerBytes = 8 + 8 + 4 + 4 + 4 + 4 + 4 + 4 + 48
    if (raw.size < headerBytes) return
    val bb = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)

    val ver = bb.long
    val staticVer = bb.long
    val hasStatic = bb.int != 0
    val numStaticPts = bb.int
    val numActivePts = bb.int
    val numTraj = bb.int
    val numLoopVerts = bb.int
    val numLidarPts = bb.int

    val r00 = bb.float; bb.float; bb.float
    val r10 = bb.float; bb.float; bb.float
    bb.float; bb.float; bb.float
    val rx = bb.float
    val ry = bb.float
    val rz = bb.float
    val rYaw = atan2(r10, r00)

    if (numStaticPts < 0 || numActivePts < 0 || numTraj < 0 || numLoopVerts < 0 || numLidarPts < 0) return
    val staticPosBytesL = if (hasStatic) numStaticPts.toLong() * 12L else 0L
    val staticColBytesL = if (hasStatic) numStaticPts.toLong() * 4L else 0L
    val activePosBytesL = numActivePts.toLong() * 12L
    val activeColBytesL = numActivePts.toLong() * 4L
    val trajBytesL = numTraj.toLong() * 12L
    val loopBytesL = numLoopVerts.toLong() * 12L
    val lidarBytesL = numLidarPts.toLong() * 12L
    val neededBytes = staticPosBytesL + staticColBytesL + activePosBytesL + activeColBytesL +
      trajBytesL + loopBytesL + lidarBytesL
    if (neededBytes > bb.remaining().toLong()) return

    if (rx.isFinite() && ry.isFinite() && rz.isFinite() && rYaw.isFinite()) {
      robotX = rx
      robotY = ry
      robotZ = rz
      robotYaw = rYaw
    }

    var cursor = bb.position()
    if (hasStatic) {
      val staticPosBytes = staticPosBytesL.toInt()
      val staticColBytes = staticColBytesL.toInt()
      if (numStaticPts > 0) {
        uploadSliceToVbo(vbos[1], raw, cursor, staticPosBytes, GLES30.GL_STATIC_DRAW)
        cursor += staticPosBytes
        uploadSliceToVbo(vbos[2], raw, cursor, staticColBytes, GLES30.GL_STATIC_DRAW)
        cursor += staticColBytes
      } else if (staticPointCount > 0) {
        clearVbo(vbos[1], GLES30.GL_STATIC_DRAW)
        clearVbo(vbos[2], GLES30.GL_STATIC_DRAW)
      }
      staticPointCount = numStaticPts
      lastStaticVersion = staticVer
    }

    val activePosBytes = activePosBytesL.toInt()
    val activeColBytes = activeColBytesL.toInt()
    if (numActivePts > 0) {
      uploadSliceToVbo(vbos[3], raw, cursor, activePosBytes, GLES30.GL_DYNAMIC_DRAW)
      cursor += activePosBytes
      uploadSliceToVbo(vbos[4], raw, cursor, activeColBytes, GLES30.GL_DYNAMIC_DRAW)
      cursor += activeColBytes
    } else if (activePointCount > 0) {
      clearVbo(vbos[3], GLES30.GL_DYNAMIC_DRAW)
      clearVbo(vbos[4], GLES30.GL_DYNAMIC_DRAW)
    }
    activePointCount = numActivePts

    val trajBytes = trajBytesL.toInt()
    if (numTraj > 0) {
      uploadSliceToVbo(vbos[5], raw, cursor, trajBytes, GLES30.GL_DYNAMIC_DRAW)
      cursor += trajBytes
    } else if (trajCount > 0) {
      clearVbo(vbos[5], GLES30.GL_DYNAMIC_DRAW)
    }
    trajCount = numTraj

    val loopBytes = loopBytesL.toInt()
    if (numLoopVerts > 0) {
      uploadSliceToVbo(vbos[6], raw, cursor, loopBytes, GLES30.GL_DYNAMIC_DRAW)
      cursor += loopBytes
    } else if (loopVertCount > 0) {
      clearVbo(vbos[6], GLES30.GL_DYNAMIC_DRAW)
    }
    loopVertCount = numLoopVerts

    val lidarBytes = lidarBytesL.toInt()
    if (numLidarPts > 0) {
      uploadSliceToVbo(vbos[8], raw, cursor, lidarBytes, GLES30.GL_DYNAMIC_DRAW)
    } else if (lidarPointCount > 0) {
      clearVbo(vbos[8], GLES30.GL_DYNAMIC_DRAW)
    }
    lidarPointCount = numLidarPts

    lastSnapshotVersion = ver
  }

  private fun drawRobotFrustum() {
    val c = cos(robotYaw)
    val s = sin(robotYaw)
    val ox = robotX
    val oy = robotY
    val oz = robotZ + 0.12f

    // 4 frustum corners in world frame without any heap allocations
    val x0 = ox + 0.65f * c - 0.38f * s;  val y0 = oy + 0.65f * s + 0.38f * c;  val z0 = oz + 0.22f
    val x1 = ox + 0.65f * c + 0.38f * s;  val y1 = oy + 0.65f * s - 0.38f * c;  val z1 = oz + 0.22f
    val x2 = ox + 0.65f * c + 0.38f * s;  val y2 = oy + 0.65f * s - 0.38f * c;  val z2 = oz - 0.18f
    val x3 = ox + 0.65f * c - 0.38f * s;  val y3 = oy + 0.65f * s + 0.38f * c;  val z3 = oz - 0.18f

    var i = 0
    fun seg(ax: Float, ay: Float, az: Float, bx: Float, by: Float, bz: Float) {
      frustumFloats[i++] = ax; frustumFloats[i++] = ay; frustumFloats[i++] = az
      frustumFloats[i++] = bx; frustumFloats[i++] = by; frustumFloats[i++] = bz
    }
    seg(ox, oy, oz, x0, y0, z0)
    seg(ox, oy, oz, x1, y1, z1)
    seg(ox, oy, oz, x2, y2, z2)
    seg(ox, oy, oz, x3, y3, z3)
    seg(x0, y0, z0, x1, y1, z1)
    seg(x1, y1, z1, x2, y2, z2)
    seg(x2, y2, z2, x3, y3, z3)
    seg(x3, y3, z3, x0, y0, z0)

    frustumBuffer.position(0)
    frustumBuffer.put(frustumFloats)
    frustumBuffer.position(0)

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbos[7])
    GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, frustumFloats.size * 4, frustumBuffer, GLES30.GL_STREAM_DRAW)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    drawLinesVbo(vbos[7], 16, GLES30.GL_LINES, 0.376f, 0.647f, 0.980f, 0.95f, 3.0f)
  }

  private fun uploadGridVbo() {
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
    val fb = ByteBuffer.allocateDirect(verts.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer().apply {
      put(verts)
      position(0)
    }
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbos[0])
    GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, verts.size * 4, fb, GLES30.GL_STATIC_DRAW)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun compileShader(type: Int, src: String): Int {
    val shader = GLES30.glCreateShader(type)
    GLES30.glShaderSource(shader, src)
    GLES30.glCompileShader(shader)
    val status = IntArray(1)
    GLES30.glGetShaderiv(shader, GLES30.GL_COMPILE_STATUS, status, 0)
    if (status[0] == 0) {
      Log.e("VslamRenderer", "Shader compile error: ${GLES30.glGetShaderInfoLog(shader)}")
      GLES30.glDeleteShader(shader)
      return 0
    }
    return shader
  }

  private fun buildProgram(vsSrc: String, fsSrc: String): Int {
    val vs = compileShader(GLES30.GL_VERTEX_SHADER, vsSrc)
    val fs = compileShader(GLES30.GL_FRAGMENT_SHADER, fsSrc)
    if (vs == 0 || fs == 0) {
      if (vs != 0) GLES30.glDeleteShader(vs)
      if (fs != 0) GLES30.glDeleteShader(fs)
      return 0
    }
    val prog = GLES30.glCreateProgram()
    GLES30.glAttachShader(prog, vs)
    GLES30.glAttachShader(prog, fs)
    GLES30.glLinkProgram(prog)
    GLES30.glDeleteShader(vs)
    GLES30.glDeleteShader(fs)
    val status = IntArray(1)
    GLES30.glGetProgramiv(prog, GLES30.GL_LINK_STATUS, status, 0)
    if (status[0] == 0) {
      Log.e("VslamRenderer", "Program link error: ${GLES30.glGetProgramInfoLog(prog)}")
      GLES30.glDeleteProgram(prog)
      return 0
    }
    return prog
  }

  companion object {
    private const val MAX_REUSED_SCRATCH_BYTES = 4 * 1024 * 1024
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

    private const val LIDAR_VS = """#version 300 es
      layout(location = 0) in vec3 aPos;
      uniform mat4 uMvp;
      uniform float uPointScale;
      void main() {
        gl_Position = uMvp * vec4(aPos, 1.0);
        gl_PointSize = clamp(uPointScale / max(gl_Position.w, 0.5), 4.0, 12.0);
      }
    """

    private const val LIDAR_FS = """#version 300 es
      precision mediump float;
      uniform vec4 uColor;
      out vec4 fragColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
        fragColor = uColor;
      }
    """
  }
}
