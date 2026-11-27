package com.rawmechatronics.imucalib

import org.junit.Assert.assertArrayEquals
import org.junit.Test

class VendorIntrinsicsTest {

    @Test
    fun reordersAndroidDistortionToOpenCvBrownConrady() {
        val androidOrder = floatArrayOf(0.1f, -0.2f, 0.03f, 0.004f, -0.005f)
        val openCvOrder = VendorIntrinsics.androidDistortionToOpenCv(androidOrder)
        assertArrayEquals(
            doubleArrayOf(0.1, -0.2, 0.004, -0.005, 0.03),
            openCvOrder,
            1e-6,
        )
    }

    @Test
    fun guardsNullOrNonFiniteDistortion() {
        assertArrayEquals(DoubleArray(5), VendorIntrinsics.androidDistortionToOpenCv(null), 0.0)
        assertArrayEquals(
            DoubleArray(5),
            VendorIntrinsics.androidDistortionToOpenCv(floatArrayOf(0.1f, Float.NaN, 0f, 0f, 0f)),
            0.0,
        )
    }
}
