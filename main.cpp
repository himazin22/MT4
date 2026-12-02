#include <Novice.h>
#include <cmath>
#include <cstring>
#include <imgui.h>

// ---------- 2次元ベクトル ----------
struct Vector2 {
	float x;
	float y;
};

// ---------- 演算子 ----------
Vector2 operator+(const Vector2& a, const Vector2& b) { return {a.x + b.x, a.y + b.y}; }
Vector2 operator-(const Vector2& a, const Vector2& b) { return {a.x - b.x, a.y - b.y}; }
Vector2 operator*(float s, const Vector2& v) { return {s * v.x, s * v.y}; }

// ---------- 長さ（三平方の定理） ----------
float Length(const Vector2& v) { return std::sqrt(v.x * v.x + v.y * v.y); }

// ---------- 正規化（長さを1にする） ----------
Vector2 Normalize(const Vector2& v) {
	float length = Length(v);
	if (length == 0.0f) {
		return {0.0f, 0.0f};
	}
	return {v.x / length, v.y / length};
}

// ---------- 位置 B(t) ----------
Vector2 Bezier(const Vector2& p0, const Vector2& p1, const Vector2& p2, float t) {
	float u = 1.0f - t;
	return (u * u) * p0 + (2.0f * u * t) * p1 + (t * t) * p2;
}

// ---------- 接線ベクトル B'(t) ----------
Vector2 BezierDerivative(const Vector2& p0, const Vector2& p1, const Vector2& p2, float t) {
	float u = 1.0f - t;
	return (2.0f * u) * (p1 - p0) + (2.0f * t) * (p2 - p1);
}

// ---------- 車（先端を向きに向けた三角形）を描く ----------
void DrawCar(const Vector2& pos, const Vector2& derivative, unsigned int color) {
	Vector2 dir = Normalize(derivative); // 進む向き（長さ1）
	Vector2 side = {-dir.y, dir.x};      // 向きに直角な方向
	Vector2 tip = pos + 20.0f * dir;     // 先端
	Vector2 left = pos - (10.0f * dir) + (8.0f * side);
	Vector2 right = pos - (10.0f * dir) - (8.0f * side);
	Novice::DrawTriangle(
	    static_cast<int>(tip.x), static_cast<int>(tip.y), static_cast<int>(left.x), static_cast<int>(left.y), static_cast<int>(right.x), static_cast<int>(right.y), color, kFillModeSolid);
}

const char kWindowTitle[] = "Bezier Race";
const int kWindowWidth = 1280;
const int kWindowHeight = 720;

int WINAPI WinMain(_In_ HINSTANCE, _In_opt_ HINSTANCE, _In_ LPSTR, _In_ int) {
	Novice::Initialize(kWindowTitle, kWindowWidth, kWindowHeight);

	char keys[256] = {0};
	char preKeys[256] = {0};

	const Vector2 p0 = {200.0f, 570.0f};
	const Vector2 p1 = {800.0f, 70.0f};
	const Vector2 p2 = {1080.0f, 570.0f};

	const float kDeltaTime = 1.0f / 60.0f;
	const int kRoadSegments = 64;
	const unsigned int kColorRoad = 0xFFFFFFFF;
	const unsigned int kColorCarA = 0xFF4040FF; // 赤：t一定
	const unsigned int kColorCarB = 0x40C0FFFF; // 水色：速さ一定

	float tA = 0.0f;
	float tB = 0.0f;
	float speed = 350.0f; // 車Bの速さ(px/s)

	Vector2 prevA = Bezier(p0, p1, p2, tA);
	Vector2 prevB = Bezier(p0, p1, p2, tB);
	float measuredA = 0.0f;
	float measuredB = 0.0f;

	while (Novice::ProcessMessage() == 0) {
		Novice::BeginFrame();
		std::memcpy(preKeys, keys, 256);
		Novice::GetHitKeyStateAll(keys);

		// ===== 更新 =====
		ImGui::Begin("Race");
		ImGui::SliderFloat("speed (car B)", &speed, 100.0f, 800.0f, "%.1f", ImGuiSliderFlags_AlwaysClamp);

		// 車A：毎フレーム同じだけ t を進める（3秒で1周）
		tA += kDeltaTime / 3.0f;
		bool wrappedA = false;
		if (tA >= 1.0f) {
			tA = 0.0f;
			wrappedA = true;
		}

		// 車B：速さから h を逆算して t を進める
		Vector2 derivB = BezierDerivative(p0, p1, p2, tB);
		float h = speed * kDeltaTime / Length(derivB);
		tB += h;
		bool wrappedB = false;
		if (tB >= 1.0f) {
			tB = 0.0f;
			wrappedB = true;
		}

		Vector2 posA = Bezier(p0, p1, p2, tA);
		Vector2 posB = Bezier(p0, p1, p2, tB);
		Vector2 derivA = BezierDerivative(p0, p1, p2, tA);
		derivB = BezierDerivative(p0, p1, p2, tB);

		// 実際の速さ = 前フレームとの距離 ÷ deltaTime（戻った瞬間は測らない）
		if (!wrappedA) {
			measuredA = Length(posA - prevA) / kDeltaTime;
		}
		if (!wrappedB) {
			measuredB = Length(posB - prevB) / kDeltaTime;
		}
		prevA = posA;
		prevB = posB;

		ImGui::Text("Car A (red)  measured speed: %.1f px/s", measuredA);
		ImGui::Text("Car B (blue) measured speed: %.1f px/s", measuredB);
		ImGui::Text("Car B |B'(t)|: %.1f", Length(derivB));
		ImGui::End();

		// ===== 描画 =====
		for (int i = 0; i < kRoadSegments; ++i) {
			float t0 = static_cast<float>(i) / static_cast<float>(kRoadSegments);
			float t1 = static_cast<float>(i + 1) / static_cast<float>(kRoadSegments);
			Vector2 c0 = Bezier(p0, p1, p2, t0);
			Vector2 c1 = Bezier(p0, p1, p2, t1);
			Novice::DrawLine(static_cast<int>(c0.x), static_cast<int>(c0.y), static_cast<int>(c1.x), static_cast<int>(c1.y), kColorRoad);
		}
		DrawCar(posA, derivA, kColorCarA);
		DrawCar(posB, derivB, kColorCarB);

		Novice::EndFrame();
		if (preKeys[DIK_ESCAPE] == 0 && keys[DIK_ESCAPE] != 0) {
			break;
		}
	}

	Novice::Finalize();
	return 0;
}