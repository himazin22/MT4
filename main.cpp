#include <Novice.h>
#include <algorithm>
#include <cmath>
#include <imgui.h>
#include <vector>

struct Vector3 {
	float x, y, z;
};
struct Quaternion {
	float x, y, z, w;
};

// ----- キーフレームの型 -----
struct KeyframeVector3 {
	float time;    // 何秒の時点か
	Vector3 value; // その時の値
};
struct KeyframeQuaternion {
	float time;
	Quaternion value;
};

// ----- 補助関数 -----
Vector3 Lerp(const Vector3& a, const Vector3& b, float t) { return {(1 - t) * a.x + t * b.x, (1 - t) * a.y + t * b.y, (1 - t) * a.z + t * b.z}; }

float Dot(const Quaternion& a, const Quaternion& b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }

Quaternion Slerp(Quaternion q0, Quaternion q1, float t) {
	float dot = Dot(q0, q1);
	// 内積がマイナスなら遠回りになるので、片方を反転して近道にする
	if (dot < 0.0f) {
		q1 = {-q1.x, -q1.y, -q1.z, -q1.w};
		dot = -dot;
	}
	float scale0, scale1;
	if (dot >= 0.9995f) {
		// ほぼ同じ向きなら sin が 0 に近いので、単純な線形補間で代用
		scale0 = 1.0f - t;
		scale1 = t;
	} else {
		float theta = std::acos(dot);
		float sinTheta = std::sin(theta);
		scale0 = std::sin((1.0f - t) * theta) / sinTheta;
		scale1 = std::sin(t * theta) / sinTheta;
	}
	return {scale0 * q0.x + scale1 * q1.x, scale0 * q0.y + scale1 * q1.y, scale0 * q0.z + scale1 * q1.z, scale0 * q0.w + scale1 * q1.w};
}

// ----- CalculateValue（位置：Lerp版）-----
Vector3 CalculateValue(const std::vector<KeyframeVector3>& keyframes, float time) {
	if (time <= keyframes.front().time)
		return keyframes.front().value;
	for (size_t i = 0; i + 1 < keyframes.size(); ++i) {
		size_t next = i + 1;
		if (keyframes[i].time <= time && time <= keyframes[next].time) {
			float t = (time - keyframes[i].time) / (keyframes[next].time - keyframes[i].time);
			return Lerp(keyframes[i].value, keyframes[next].value, t);
		}
	}
	return keyframes.back().value; // 末尾以降
}

// ----- CalculateValue（回転：Slerp版）オーバーロード -----
Quaternion CalculateValue(const std::vector<KeyframeQuaternion>& keyframes, float time) {
	if (time <= keyframes.front().time)
		return keyframes.front().value;
	for (size_t i = 0; i + 1 < keyframes.size(); ++i) {
		size_t next = i + 1;
		if (keyframes[i].time <= time && time <= keyframes[next].time) {
			float t = (time - keyframes[i].time) / (keyframes[next].time - keyframes[i].time);
			return Slerp(keyframes[i].value, keyframes[next].value, t);
		}
	}
	return keyframes.back().value;
}

const char kWindowTitle[] = "Keyframe Animation";

int WINAPI WinMain(_In_ HINSTANCE, _In_opt_ HINSTANCE, _In_ LPSTR, _In_ int) {
	Novice::Initialize(kWindowTitle, 1280, 720);

	const float kDeltaTime = 1.0f / 60.0f;
	const float kDuration = 3.0f;
	const float kBoxSize = 60.0f;
	const float kPi = 3.14159265f;

	// 位置キー（4点）
	std::vector<KeyframeVector3> translateKeys = {
	    {0.0f, {240.0f, 520.0f, 0.0f} },
	    {1.0f, {640.0f, 160.0f, 0.0f} },
	    {2.0f, {1040.0f, 520.0f, 0.0f}},
	    {3.0f, {240.0f, 520.0f, 0.0f} },
	};

	// 回転キー（3点）：1.5秒は軸(0.3,1,0.2)を正規化して0.75π回転
	float len = std::sqrt(0.3f * 0.3f + 1.0f + 0.2f * 0.2f);
	float ax = 0.3f / len, ay = 1.0f / len, az = 0.2f / len;
	float half = 0.75f * kPi * 0.5f;
	std::vector<KeyframeQuaternion> rotateKeys = {
	    {0.0f, {0, 0, 0, 1}	                                                               },
	    {1.5f, {ax * std::sin(half), ay * std::sin(half), az * std::sin(half), std::cos(half)}},
	    {3.0f, {0, 0, 0, 1}	                                                               },
	};

	float currentTime = 0.0f;
	bool isPlaying = true;
	bool isLoop = true;

	while (Novice::ProcessMessage() == 0) {
		Novice::BeginFrame();

		// ===== 更新 =====
		if (isPlaying) {
			currentTime += kDeltaTime;
			if (currentTime > kDuration) {
				if (isLoop) {
					currentTime = std::fmod(currentTime, kDuration);
				} else {
					currentTime = kDuration;
					isPlaying = false;
				}
			}
		}

		Vector3 translate = CalculateValue(translateKeys, currentTime);
		Quaternion rotate = CalculateValue(rotateKeys, currentTime);

		// ===== ImGui =====
		ImGui::Begin("Keyframe Animation (Linear)");
		if (ImGui::Button(isPlaying ? "Pause" : "Play")) {
			if (!isPlaying && currentTime >= kDuration)
				currentTime = 0.0f; // 末尾で止まっていたら先頭へ
			isPlaying = !isPlaying;
		}
		ImGui::SameLine();
		ImGui::Checkbox("Loop", &isLoop);
		ImGui::SliderFloat("Time (s)", &currentTime, 0.0f, kDuration);
		ImGui::Separator();
		ImGui::Text("Translate: (%.1f, %.1f, %.1f)", translate.x, translate.y, translate.z);
		ImGui::Text("Rotate:    (%.2f, %.2f, %.2f, %.2f)", rotate.x, rotate.y, rotate.z, rotate.w);
		ImGui::End();

		// ===== 描画 =====
		// キーの折れ線と各キー点
		for (size_t i = 0; i + 1 < translateKeys.size(); ++i) {
			Novice::DrawLine(
			    static_cast<int>(translateKeys[i].value.x), static_cast<int>(translateKeys[i].value.y), static_cast<int>(translateKeys[i + 1].value.x), static_cast<int>(translateKeys[i + 1].value.y),
			    0xFFFFFFFF);
		}
		for (const auto& k : translateKeys) {
			Novice::DrawEllipse(static_cast<int>(k.value.x), static_cast<int>(k.value.y), 5, 5, 0.0f, 0xFFFFFFFF, kFillModeSolid);
		}
		// 補間した位置の四角形
		Novice::DrawBox(
		    static_cast<int>(translate.x - kBoxSize * 0.5f), static_cast<int>(translate.y - kBoxSize * 0.5f), static_cast<int>(kBoxSize), static_cast<int>(kBoxSize), 0.0f, 0x4FC3F7FF, kFillModeSolid);

		Novice::EndFrame();
	}

	Novice::Finalize();
	return 0;
}