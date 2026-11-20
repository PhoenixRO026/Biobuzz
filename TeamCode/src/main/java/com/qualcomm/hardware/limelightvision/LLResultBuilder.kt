package com.qualcomm.hardware.limelightvision

import org.json.JSONObject

object LLResultBuilder {
    fun emptyResult(): LLResult {
        return LLResult.parse(JSONObject())
    }
}