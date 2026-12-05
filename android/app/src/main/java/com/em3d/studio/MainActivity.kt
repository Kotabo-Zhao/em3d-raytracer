package com.em3d.studio

import android.annotation.SuppressLint
import android.os.Bundle
import android.webkit.JavascriptInterface
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import androidx.appcompat.app.AppCompatActivity

class Em3dNative {
    companion object {
        init {
            System.loadLibrary("em3d_jni")
        }
    }

    external fun runLinkJson(
        mcs: Int, snrDb: Double, inrDb: Double, nRx: Int, nLay: Int,
        ceMode: Int, mrcEn: Int, chanIdx: Int, paIboDb: Double,
        dpdEn: Int, oobDbm: Double, oobMhz: Double, adcBits: Int, seed: Int
    ): String

    external fun runRfJson(
        backoffDb: Double, pnTpl: Int, iqG: Double, iqPh: Double, sfoPpm: Double
    ): String

    external fun runSlsJson(nRings: Int, isdM: Double, tiltDeg: Double): String
    external fun getEduJson(): String
    external fun runFaultJson(probIdx: Int): String

    @JavascriptInterface
    fun jsRunLink(
        mcs: Int, snrDb: Double, inrDb: Double, nRx: Int, nLay: Int,
        ceMode: Int, mrcEn: Int, chanIdx: Int, paIboDb: Double,
        dpdEn: Int, oobDbm: Double, oobMhz: Double, adcBits: Int, seed: Int
    ): String = runLinkJson(
        mcs, snrDb, inrDb, nRx, nLay, ceMode, mrcEn, chanIdx,
        paIboDb, dpdEn, oobDbm, oobMhz, adcBits, seed
    )

    @JavascriptInterface
    fun jsRunRf(backoffDb: Double, pnTpl: Int, iqG: Double, iqPh: Double, sfoPpm: Double): String =
        runRfJson(backoffDb, pnTpl, iqG, iqPh, sfoPpm)

    @JavascriptInterface
    fun jsRunSls(nRings: Int, isdM: Double, tiltDeg: Double): String =
        runSlsJson(nRings, isdM, tiltDeg)

    @JavascriptInterface
    fun jsGetEdu(): String = getEduJson()

    @JavascriptInterface
    fun jsRunFault(probIdx: Int): String = runFaultJson(probIdx)
}

class MainActivity : AppCompatActivity() {
    private lateinit var webView: WebView
    private val nativeBridge = Em3dNative()

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        webView = WebView(this)
        setContentView(webView)
        webView.settings.apply {
            javaScriptEnabled = true
            domStorageEnabled = true
            cacheMode = WebSettings.LOAD_NO_CACHE
            builtInZoomControls = false
            useWideViewPort = true
            loadWithOverviewMode = true
        }
        webView.webViewClient = WebViewClient()
        webView.addJavascriptInterface(nativeBridge, "Em3dNative")
        webView.loadUrl("file:///android_asset/index.html")
    }
}
