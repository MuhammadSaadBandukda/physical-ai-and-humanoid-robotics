import requests
import sys

BASE_URL = "http://localhost:8000"

def test_e2e():
    print("Starting E2E Test...")
    
    # 1. Signup
    signup_data = {
        "email": "testuser_e2e@example.com",
        "password": "password123",
        "full_name": "Test User",
        "hardware_profile": "rtx"
    }
    
    print(f"\n1. Testing Signup ({signup_data['email']})...")
    try:
        resp = requests.post(f"{BASE_URL}/api/auth/signup", json=signup_data)
        if resp.status_code == 200 or resp.status_code == 201:
            print("[PASS] Signup successful")
            token = resp.json()["token"]
        elif resp.status_code == 409 or (resp.status_code == 400 and "already exists" in resp.text):
            print("[INFO] User already exists, trying login...")
            # Try login
            login_data = {"email": signup_data["email"], "password": signup_data["password"]}
            resp = requests.post(f"{BASE_URL}/api/auth/login", json=login_data)
            if resp.status_code == 200:
                 print("[PASS] Login successful")
                 token = resp.json()["token"]
            else:
                 print(f"[FAIL] Login failed: {resp.text}")
                 sys.exit(1)
        else:
            print(f"[FAIL] Signup failed: {resp.status_code} {resp.text}")
            sys.exit(1)
    except Exception as e:
        print(f"[FAIL] Connection error: {e}")
        sys.exit(1)
        
    # 2. Verify Token
    print("\n2. Verifying Token (Get Profile)...")
    headers = {"Authorization": f"Bearer {token}"}
    resp = requests.get(f"{BASE_URL}/api/auth/me", headers=headers)
    if resp.status_code == 200:
        print(f"[PASS] Profile retrieved: {resp.json()['email']}")
    else:
        print(f"[FAIL] Profile retrieval failed: {resp.text}")
        sys.exit(1)

    # 3. Chat RAG
    print("\n3. Testing Chat RAG...")
    query = "What is ROS 2?"
    print(f"Query: {query}")
    resp = requests.post(f"{BASE_URL}/api/chat", json={"query": query}, headers=headers)
    
    if resp.status_code == 200:
        data = resp.json()
        print("[PASS] Chat response received")
        print(f"Answer: {data['answer'][:100]}...")
        print(f"Sources: {len(data['sources'])}")
        for i, src in enumerate(data['sources']):
            print(f"  Source {i+1}: {src.get('title')} ({src.get('relative_path')})")
    else:
        print(f"[FAIL] Chat failed: {resp.status_code} {resp.text}")
        sys.exit(1)

    print("\n[SUCCESS] All E2E tests passed!")

if __name__ == "__main__":
    test_e2e()
