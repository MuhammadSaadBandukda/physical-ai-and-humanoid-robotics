import { useAuth } from '../context/AuthContext';

// Define the User Profile interface based on the Spec
export interface UserProfile {
  id: string;
  email: string;
  hardwareProfile: 'RTX' | 'JETSON';
  language: 'EN' | 'UR';
}

export const useUserProfile = () => {
  const { user, loading } = useAuth();

  // Transform auth user to UserProfile format
  const profile: UserProfile | null = user
    ? {
        id: user.id,
        email: user.email,
        hardwareProfile: user.hardware_profile.toUpperCase() as 'RTX' | 'JETSON',
        language: 'EN', // Default language
      }
    : null;

  return { user: profile, loading, error: null };
};
