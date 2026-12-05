/**
 * Authentication Context
 *
 * Provides authentication state and methods throughout the app.
 * Manages JWT tokens in localStorage and user session state.
 */

import React, { createContext, useContext, useState, useEffect, ReactNode } from 'react';
import apiClient from '../lib/apiClient';

// User type matching backend
interface User {
  id: string;
  email: string;
  name: string;
  hardware_profile: string;
  created_at: string;
}

// Auth context interface
interface AuthContextType {
  user: User | null;
  loading: boolean;
  error: string | null;
  login: (email: string, password: string) => Promise<void>;
  signup: (email: string, password: string, name: string, hardwareProfile: string) => Promise<void>;
  logout: () => Promise<void>;
  clearError: () => void;
}

// Create context
const AuthContext = createContext<AuthContextType | undefined>(undefined);

// Provider props
interface AuthProviderProps {
  children: ReactNode;
}

// Auth Provider Component
export const AuthProvider: React.FC<AuthProviderProps> = ({ children }) => {
  const [user, setUser] = useState<User | null>(null);
  const [loading, setLoading] = useState<boolean>(true);
  const [error, setError] = useState<string | null>(null);

  // Load user on mount if token exists
  useEffect(() => {
    const loadUser = async () => {
      const token = localStorage.getItem('auth_token');
      if (token) {
        try {
          const response = await apiClient.get('/api/auth/me');
          setUser(response.data);
        } catch (err) {
          // Token invalid or expired, clear it
          localStorage.removeItem('auth_token');
          console.error('Failed to load user:', err);
        }
      }
      setLoading(false);
    };

    loadUser();
  }, []);

  // Listen for unauthorized events from apiClient interceptor
  useEffect(() => {
    const handleUnauthorized = () => {
      setUser(null);
      setError('Your session has expired. Please login again.');
    };

    window.addEventListener('auth:unauthorized', handleUnauthorized);
    return () => {
      window.removeEventListener('auth:unauthorized', handleUnauthorized);
    };
  }, []);

  // Login function
  const login = async (email: string, password: string) => {
    setError(null);
    setLoading(true);

    try {
      const response = await apiClient.post('/api/auth/login', {
        email,
        password,
      });

      const { user: userData, token } = response.data;

      // Store token in localStorage
      localStorage.setItem('auth_token', token);

      // Update user state
      setUser(userData);
    } catch (err: any) {
      const errorMessage = err.response?.data?.detail || 'Login failed. Please try again.';
      setError(errorMessage);
      throw new Error(errorMessage);
    } finally {
      setLoading(false);
    }
  };

  // Signup function
  const signup = async (
    email: string,
    password: string,
    name: string,
    hardwareProfile: string
  ) => {
    setError(null);
    setLoading(true);

    try {
      const response = await apiClient.post('/api/auth/signup', {
        email,
        password,
        full_name: name,
        hardware_profile: hardwareProfile.toLowerCase(),
      });

      const { user: userData, token } = response.data;

      // Store token in localStorage
      localStorage.setItem('auth_token', token);

      // Update user state
      setUser(userData);
    } catch (err: any) {
      const errorMessage = err.response?.data?.detail || 'Signup failed. Please try again.';
      setError(errorMessage);
      throw new Error(errorMessage);
    } finally {
      setLoading(false);
    }
  };

  // Logout function
  const logout = async () => {
    setLoading(true);

    try {
      // Call logout endpoint to expire session
      await apiClient.delete('/api/auth/logout');
    } catch (err) {
      console.error('Logout API call failed:', err);
      // Continue with local logout even if API fails
    } finally {
      // Clear local state and token
      localStorage.removeItem('auth_token');
      setUser(null);
      setLoading(false);
    }
  };

  // Clear error
  const clearError = () => {
    setError(null);
  };

  const value: AuthContextType = {
    user,
    loading,
    error,
    login,
    signup,
    logout,
    clearError,
  };

  return <AuthContext.Provider value={value}>{children}</AuthContext.Provider>;
};

// Custom hook to use auth context
export const useAuth = () => {
  const context = useContext(AuthContext);
  if (context === undefined) {
    throw new Error('useAuth must be used within an AuthProvider');
  }
  return context;
};

export default AuthContext;
