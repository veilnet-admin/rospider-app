package org.veilnet.vslam

import android.content.Context
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.LifecycleOwner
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

  private var activePointerId = MotionEvent.INVALID_POINTER_ID
  private var lastX = 0f
  private var lastY = 0f
  private var scaling = false
  private var lifecycleOwner: LifecycleOwner? = null

  private val lifecycleObserver = LifecycleEventObserver { _, event ->
    when (event) {
      Lifecycle.Event.ON_RESUME -> glView.onResume()
      Lifecycle.Event.ON_PAUSE -> glView.onPause()
      else -> {}
    }
  }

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
    renderer.setRobotId(id)
  }

  fun setFollow(on: Boolean) {
    renderer.setFollow(on)
  }

  fun setShowLidar(on: Boolean) {
    renderer.setShowLidar(on)
  }

  override fun onTouchEvent(event: MotionEvent): Boolean {
    scaleDetector.onTouchEvent(event)
    when (event.actionMasked) {
      MotionEvent.ACTION_DOWN -> {
        parent?.requestDisallowInterceptTouchEvent(true)
        activePointerId = event.getPointerId(0)
        lastX = event.x
        lastY = event.y
        return true
      }
      MotionEvent.ACTION_POINTER_UP -> {
        // Re-anchor remaining finger so releasing a pinch never triggers a pan jump
        val liftedIdx = event.actionIndex
        val liftedId = event.getPointerId(liftedIdx)
        if (liftedId == activePointerId) {
          val newIdx = if (liftedIdx == 0) 1 else 0
          if (newIdx < event.pointerCount) {
            activePointerId = event.getPointerId(newIdx)
            lastX = event.getX(newIdx)
            lastY = event.getY(newIdx)
          } else {
            activePointerId = MotionEvent.INVALID_POINTER_ID
          }
        } else if (activePointerId != MotionEvent.INVALID_POINTER_ID) {
          val curIdx = event.findPointerIndex(activePointerId)
          if (curIdx >= 0) {
            lastX = event.getX(curIdx)
            lastY = event.getY(curIdx)
          }
        }
        return true
      }
      MotionEvent.ACTION_MOVE -> {
        if (!scaling && event.pointerCount == 1 && activePointerId != MotionEvent.INVALID_POINTER_ID) {
          val idx = event.findPointerIndex(activePointerId)
          if (idx >= 0) {
            val x = event.getX(idx)
            val y = event.getY(idx)
            val dx = x - lastX
            val dy = y - lastY
            lastX = x
            lastY = y
            if (hypot(dx.toDouble(), dy.toDouble()) > 1.5) {
              if (renderer.followRobot) {
                renderer.setFollow(false)
                onFollowChange(mapOf("follow" to false))
              }
              renderer.panByPixels(dx, dy)
            }
          }
        }
        return true
      }
      MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
        activePointerId = MotionEvent.INVALID_POINTER_ID
        return true
      }
    }
    return super.onTouchEvent(event)
  }

  override fun onAttachedToWindow() {
    super.onAttachedToWindow()
    val owner = appContext.currentActivity as? LifecycleOwner
    if (owner != null) {
      lifecycleOwner = owner
      // LifecycleRegistry replays ON_RESUME immediately if already resumed, and avoids resuming while paused
      owner.lifecycle.addObserver(lifecycleObserver)
    } else {
      glView.onResume()
    }
  }

  override fun onDetachedFromWindow() {
    lifecycleOwner?.lifecycle?.removeObserver(lifecycleObserver)
    lifecycleOwner = null
    glView.onPause()
    super.onDetachedFromWindow()
  }
}
