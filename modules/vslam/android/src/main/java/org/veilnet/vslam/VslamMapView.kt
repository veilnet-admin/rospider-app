package org.veilnet.vslam

import android.content.Context
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import expo.modules.kotlin.AppContext
import expo.modules.kotlin.viewevent.EventDispatcher
import expo.modules.kotlin.views.ExpoView
import kotlin.math.hypot

class VslamMapView(context: Context, appContext: AppContext) : ExpoView(context, appContext) {
  override val shouldUseAndroidLayout: Boolean = true

  val onFollowChange by EventDispatcher()

  private val renderer = VslamMapRenderer()
  private val glView = GLSurfaceView(context).apply {
    setEGLContextClientVersion(3)
    setEGLConfigChooser(8, 8, 8, 8, 16, 0)
    setRenderer(renderer)
    renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
    layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
  }

  private var lastX = 0f
  private var lastY = 0f
  private var dragging = false
  private var scaling = false

  private val scaleDetector = ScaleGestureDetector(
    context,
    object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
      override fun onScaleBegin(detector: ScaleGestureDetector): Boolean {
        scaling = true
        return true
      }

      override fun onScale(detector: ScaleGestureDetector): Boolean {
        renderer.zoomByScale(detector.scaleFactor)
        return true
      }

      override fun onScaleEnd(detector: ScaleGestureDetector) {
        scaling = false
      }
    }
  )

  init {
    addView(glView)
  }

  fun setRobotId(id: String) {
    renderer.robotId = id
  }

  fun setFollow(on: Boolean) {
    renderer.setFollow(on)
  }

  override fun onTouchEvent(event: MotionEvent): Boolean {
    scaleDetector.onTouchEvent(event)
    when (event.actionMasked) {
      MotionEvent.ACTION_DOWN -> {
        lastX = event.x
        lastY = event.y
        dragging = true
        return true
      }
      MotionEvent.ACTION_MOVE -> {
        if (dragging && !scaling && event.pointerCount == 1) {
          val dx = event.x - lastX
          val dy = event.y - lastY
          lastX = event.x
          lastY = event.y
          if (hypot(dx.toDouble(), dy.toDouble()) > 1.5) {
            if (renderer.followRobot) {
              renderer.setFollow(false)
              onFollowChange(mapOf("follow" to false))
            }
            renderer.panByPixels(dx, dy)
          }
        }
        return true
      }
      MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
        dragging = false
        return true
      }
    }
    return super.onTouchEvent(event)
  }

  override fun onAttachedToWindow() {
    super.onAttachedToWindow()
    glView.onResume()
  }

  override fun onDetachedFromWindow() {
    glView.onPause()
    super.onDetachedFromWindow()
  }
}
