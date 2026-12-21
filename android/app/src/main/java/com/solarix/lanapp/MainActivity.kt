package com.solarix.lanapp

import android.annotation.SuppressLint
import android.content.res.Configuration
import android.graphics.Color
import android.net.Uri
import android.os.Bundle
import android.view.View
import android.view.ViewGroup
import android.webkit.JavascriptInterface
import android.webkit.JsResult
import android.webkit.WebChromeClient
import android.webkit.WebResourceRequest
import android.webkit.WebResourceResponse
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.FrameLayout
import java.io.ByteArrayInputStream
import androidx.activity.OnBackPressedCallback
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat

class MainActivity : AppCompatActivity() {
    private lateinit var rootContainer: FrameLayout
    private lateinit var webView: WebView
    private lateinit var fullscreenContainer: FrameLayout
    private var customView: View? = null
    private var customViewCallback: WebChromeClient.CustomViewCallback? = null
    private var activeDialog: AlertDialog? = null
    private var activeJsResult: JsResult? = null
    private var allowedOrigin: String = ""

    inner class NativeBridge {
        @JavascriptInterface
        fun onThemeChanged(dark: Boolean) {
            runOnUiThread {
                applySystemChrome(dark)
            }
        }
    }

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        WindowCompat.setDecorFitsSystemWindows(window, false)

        val app = application as SolarixApplication
        val port = app.localServer.port
        allowedOrigin = "http://127.0.0.1:$port"

        rootContainer = FrameLayout(this).apply {
            layoutParams = ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.MATCH_PARENT,
            )
        }
        webView = WebView(this).apply {
            layoutParams = FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT,
                FrameLayout.LayoutParams.MATCH_PARENT,
            )
        }
        fullscreenContainer = FrameLayout(this).apply {
            layoutParams = FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT,
                FrameLayout.LayoutParams.MATCH_PARENT,
            )
            setBackgroundColor(Color.BLACK)
            visibility = View.GONE
        }

        rootContainer.addView(webView)
        rootContainer.addView(fullscreenContainer)
        setContentView(rootContainer)

        val initialDark = (resources.configuration.uiMode and Configuration.UI_MODE_NIGHT_MASK) ==
            Configuration.UI_MODE_NIGHT_YES
        applySystemChrome(initialDark)

        ViewCompat.setOnApplyWindowInsetsListener(rootContainer) { v, insets ->
            if (customView != null) {
                v.setPadding(0, 0, 0, 0)
            } else {
                val bars = insets.getInsets(
                    WindowInsetsCompat.Type.systemBars() or WindowInsetsCompat.Type.displayCutout(),
                )
                v.setPadding(bars.left, bars.top, bars.right, bars.bottom)
            }
            insets
        }

        configureWebView()

        onBackPressedDispatcher.addCallback(
            this,
            object : OnBackPressedCallback(true) {
                override fun handleOnBackPressed() {
                    if (customView != null) {
                        hideFullscreenView()
                    } else if (webView.canGoBack()) {
                        webView.goBack()
                    } else {
                        isEnabled = false
                        onBackPressedDispatcher.onBackPressed()
                    }
                }
            },
        )

        webView.loadUrl(app.localServer.launchUrl())
    }

    @SuppressLint("SetJavaScriptEnabled")
    private fun configureWebView() {
        webView.settings.apply {
            javaScriptEnabled = true
            domStorageEnabled = true
            useWideViewPort = true
            loadWithOverviewMode = true
            allowFileAccess = false
            allowContentAccess = false
            mixedContentMode = WebSettings.MIXED_CONTENT_NEVER_ALLOW
            cacheMode = WebSettings.LOAD_NO_CACHE
            builtInZoomControls = false
            displayZoomControls = false
            setSupportMultipleWindows(false)
        }
        webView.addJavascriptInterface(NativeBridge(), "SolarixNative")

        webView.webViewClient = object : WebViewClient() {
            override fun shouldOverrideUrlLoading(
                view: WebView?,
                request: WebResourceRequest?,
            ): Boolean {
                val uri = request?.url ?: return true
                return !isAllowedLoopback(uri)
            }

            override fun shouldInterceptRequest(
                view: WebView?,
                request: WebResourceRequest?,
            ): WebResourceResponse? {
                val uri = request?.url ?: return forbiddenResponse()
                if (isAllowedLoopback(uri) || uri.scheme == "data") {
                    return null
                }
                return forbiddenResponse()
            }
        }

        webView.webChromeClient = object : WebChromeClient() {
            override fun onJsAlert(
                view: WebView?,
                url: String?,
                message: String?,
                result: JsResult,
            ): Boolean {
                if (isFinishing || isDestroyed) {
                    result.cancel()
                    return true
                }
                dismissActiveJsPrompt()
                activeJsResult = result
                activeDialog = AlertDialog.Builder(this@MainActivity)
                    .setMessage(message.orEmpty())
                    .setPositiveButton("확인") { _, _ ->
                        completeJsPrompt(confirm = true)
                    }
                    .setOnCancelListener {
                        completeJsPrompt(confirm = false)
                    }
                    .show()
                return true
            }

            override fun onJsConfirm(
                view: WebView?,
                url: String?,
                message: String?,
                result: JsResult,
            ): Boolean {
                if (isFinishing || isDestroyed) {
                    result.cancel()
                    return true
                }
                dismissActiveJsPrompt()
                activeJsResult = result
                activeDialog = AlertDialog.Builder(this@MainActivity)
                    .setMessage(message.orEmpty())
                    .setPositiveButton("확인") { _, _ ->
                        completeJsPrompt(confirm = true)
                    }
                    .setNegativeButton("취소") { _, _ ->
                        completeJsPrompt(confirm = false)
                    }
                    .setOnCancelListener {
                        completeJsPrompt(confirm = false)
                    }
                    .show()
                return true
            }

            override fun onShowCustomView(view: View?, callback: CustomViewCallback?) {
                if (view == null) return
                if (customView != null) {
                    callback?.onCustomViewHidden()
                    return
                }
                customView = view
                customViewCallback = callback
                fullscreenContainer.addView(view)
                fullscreenContainer.visibility = View.VISIBLE
                webView.visibility = View.GONE
                rootContainer.setPadding(0, 0, 0, 0)
                WindowInsetsControllerCompat(window, rootContainer).apply {
                    hide(WindowInsetsCompat.Type.systemBars())
                    systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
                }
            }

            override fun onHideCustomView() {
                hideFullscreenView()
            }
        }
    }

    private fun hideFullscreenView() {
        val view = customView ?: return
        fullscreenContainer.removeView(view)
        fullscreenContainer.visibility = View.GONE
        webView.visibility = View.VISIBLE
        customView = null
        customViewCallback?.onCustomViewHidden()
        customViewCallback = null
        WindowInsetsControllerCompat(window, rootContainer).show(WindowInsetsCompat.Type.systemBars())
        ViewCompat.requestApplyInsets(rootContainer)
    }

    private fun applySystemChrome(dark: Boolean) {
        val bg = if (dark) Color.parseColor("#11262f") else Color.WHITE
        rootContainer.setBackgroundColor(bg)
        webView.setBackgroundColor(bg)
        WindowInsetsControllerCompat(window, rootContainer).apply {
            isAppearanceLightStatusBars = !dark
            isAppearanceLightNavigationBars = !dark
        }
    }

    private fun forbiddenResponse(): WebResourceResponse =
        WebResourceResponse(
            "text/plain",
            "utf-8",
            403,
            "Forbidden",
            emptyMap(),
            ByteArrayInputStream(ByteArray(0)),
        )

    private fun isAllowedLoopback(uri: Uri): Boolean {
        val base = Uri.parse(allowedOrigin)
        return uri.scheme == base.scheme && uri.host == base.host && uri.port == base.port
    }

    private fun completeJsPrompt(confirm: Boolean) {
        val result = activeJsResult
        activeJsResult = null
        activeDialog = null
        if (result != null) {
            if (confirm) result.confirm() else result.cancel()
        }
    }

    private fun dismissActiveJsPrompt() {
        val dialog = activeDialog
        activeDialog = null
        dialog?.dismiss()
        val result = activeJsResult
        activeJsResult = null
        result?.cancel()
    }

    override fun onPause() {
        super.onPause()
        webView.onPause()
    }

    override fun onResume() {
        super.onResume()
        webView.onResume()
    }

    override fun onDestroy() {
        dismissActiveJsPrompt()
        hideFullscreenView()
        webView.removeJavascriptInterface("SolarixNative")
        webView.stopLoading()
        webView.destroy()
        super.onDestroy()
    }
}
