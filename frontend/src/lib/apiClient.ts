/**
 * API Client with authentication token interceptor
 *
 * This axios instance automatically attaches JWT tokens to requests
 * and handles 401 errors by clearing auth state.
 */

import axios from 'axios';

// API base URL - default to localhost for development
// In production, this should be configured via docusaurus.config.ts customFields
const API_BASE_URL = 'http://localhost:8000';

// Create axios instance
const apiClient = axios.create({
  baseURL: API_BASE_URL,
  timeout: 30000, // 30 second timeout
  headers: {
    'Content-Type': 'application/json',
  },
});

// Request interceptor - attach auth token to all requests
apiClient.interceptors.request.use(
  (config) => {
    const token = localStorage.getItem('auth_token');
    if (token) {
      config.headers.Authorization = `Bearer ${token}`;
    }
    return config;
  },
  (error) => {
    return Promise.reject(error);
  }
);

// Response interceptor - handle 401 errors
apiClient.interceptors.response.use(
  (response) => {
    return response;
  },
  (error) => {
    if (error.response?.status === 401) {
      // Clear auth state on 401
      localStorage.removeItem('auth_token');
      // Optionally trigger a custom event to notify AuthContext
      window.dispatchEvent(new Event('auth:unauthorized'));
    }
    return Promise.reject(error);
  }
);

export interface ChatSource {
  title: string;
  module: string;
  relative_path?: string;
  excerpt: string;
  score: number;
}

export interface ChatResponse {
  answer: string;
  sources: ChatSource[];
}

export const chatApi = {
  ask: async (query: string): Promise<ChatResponse> => {
    const response = await apiClient.post<ChatResponse>('/api/chat', { query });
    return response.data;
  }
};

export default apiClient;